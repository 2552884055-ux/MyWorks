#!/usr/bin/env python3
"""Generate a GB/T 1526 / ISO 5807 standard flowchart of the entire Mid-360 + REVE + EGO + ToF pipeline.

Follows thesis_plot_style.py (A4 width 148 mm, Mainland GB Simplified Songti + Liberation Serif,
pure white background, semantic academic palette, Cairo vector PDF + SVG + 600 DPI PNG).
Standard flowchart symbols used:
  - Stadium (rounded terminator) : Start / Cycle End
  - Parallelogram                : Data Input / Control Output
  - Rectangle                    : Processing Step
  - Diamond                      : Decision Branch (Yes / No)
"""

import argparse
import os
import sys

import matplotlib.patches as mpatches
import matplotlib.pyplot as plt

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from thesis_plot_style import (
    FIG_FULL_W,
    MM_TO_IN,
    apply_thesis_style,
    save_thesis_figure,
)

NAVY = "#1B3B6F"
NAVY_BG = "#F3F6FB"
VERMILION = "#D94E28"
VERMILION_BG = "#FDF4F1"
EMERALD = "#2E7D5B"
EMERALD_BG = "#F2F8F5"
CHARCOAL = "#1A1A1A"
GRAY_BG = "#F7F8FA"
ARROW = "#232B38"

TEXTS = {
    "zh": {
        "start": "开始：系统初始化与静态重力对准",
        "input": "传感器与任务输入：Mid-360 点云/IMU、REVE 速度、四路 ToF、map 系全局航点",
        "imu_proc": "IMU 前向传播、点云去畸变与 200 Hz 雷达延迟反向补偿 (-112 ms)",
        "dec_radar": "REVE 速度通过 3.5 m/s 多径\n硬门控与卡方/自洽检验？",
        "yes": "是",
        "no": "否",
        "joint_ieskf": "激光点面 + 雷达多普勒联合 IESKF\n迭代求解（Schmidt-Kalman 零偏隔离）",
        "lidar_only": "仅激光点面 IESKF 更新\n（隔离多径野值帧）",
        "body_kin": "body_kinematics 重力调平与机体中心折算\n输出连续零跳变 planning_map → base_link (/body_odometry, 点云)",
        "dec_loop": "后端 loop_backend 检测到\n有效回环且 ICP 收敛？",
        "loop_opt": "4-DoF 位姿图优化更新\nTF: map → planning_map",
        "no_loop": "保持当前 map → planning_map\n局部里程计连续无跳变",
        "goal_bridge": "global_goal_bridge 查最新 TF 将 map 全局航点 / 返航点\n重投影至 planning_map 系（/planning/local_goal）",
        "ego_plan": "EGO-Planner 滚动局部占据栅格 + 射线清障（折返防假墙）\nB-样条避障轨迹优化与 traj_server 采样（/position_cmd）",
        "dec_tof": "四路 ToF 测距是否进入\n减速 / 刹停安全区？",
        "tof_clamp": "PX4Ctrl 内置 ToF 模块动态压低\n朝障期望速度/加速度（必要时刹停）",
        "tof_pass": "保持 EGO 期望指令直通\n线性位置-姿态控制解算",
        "output": "最终控制输出：ToF 约束后期望运动 (/debugPx4ctrl) 与姿态/推力 (/mavros/setpoint_raw/attitude)",
        "end": "输出至执行端 / 下一周期循环（返航悬停达标切入精准降落）",
        "leg_term": "起止框",
        "leg_io": "输入/输出",
        "leg_proc": "处理框",
        "leg_dec": "判断框",
    },
    "en": {
        "start": "Start: System Initialization & Static Gravity Alignment",
        "input": "Inputs: Mid-360 LiDAR/IMU, REVE Velocity, 4-Way ToF, map Global Waypoints",
        "imu_proc": "IMU Propagation, Deskewing & 200 Hz Radar Delay Backward Comp. (-112 ms)",
        "dec_radar": "REVE passes 3.5 m/s gate\n& chi2/consistency check?",
        "yes": "Yes",
        "no": "No",
        "joint_ieskf": "Joint LiDAR-Radar IESKF Update\n(Schmidt-Kalman Bias Isolation)",
        "lidar_only": "LiDAR-Only IESKF Update\n(Reject Multipath Outlier)",
        "body_kin": "body_kinematics Gravity Alignment & Body-Center Transform\nContinuous Jump-Free planning_map → base_link (/body_odometry, Cloud)",
        "dec_loop": "loop_backend detects valid\nloop & ICP converges?",
        "loop_opt": "4-DoF Pose-Graph Opt.\nUpdate map → planning_map",
        "no_loop": "Keep map → planning_map\nJump-Free Local Odometry",
        "goal_bridge": "global_goal_bridge Re-projects map Waypoint / RTH Site\ninto planning_map via Latest TF (/planning/local_goal)",
        "ego_plan": "EGO-Planner Rolling Occupancy Grid + Raycast Clearing\nB-Spline Trajectory Optimization & traj_server (/position_cmd)",
        "dec_tof": "4-Way ToF enters slow /\nbraking safety zone?",
        "tof_clamp": "PX4Ctrl ToF Safety Limiter Clamps\nToward-Obstacle Vel/Acc (or Brake)",
        "tof_pass": "Pass EGO Reference Directly\nLinear Position-Attitude Control",
        "output": "Final Outputs: ToF-Constrained Vel/Acc (/debugPx4ctrl) & Attitude/Thrust (/setpoint_raw/attitude)",
        "end": "Send to Actuator / Next Cycle (Trigger Precision Land When Settled)",
        "leg_term": "Start/End",
        "leg_io": "Input/Output",
        "leg_proc": "Process",
        "leg_dec": "Decision",
    },
}


def draw_stadium(ax, cx, cy, w, h, text, edge=CHARCOAL, bg=GRAY_BG, fg=CHARCOAL, fs=7.4):
    r = h / 2.0
    patch = mpatches.FancyBboxPatch(
        (cx - w / 2.0, cy - h / 2.0), w, h,
        boxstyle=f"round,pad=0.0,rounding_size={r}",
        facecolor=bg, edgecolor=edge, linewidth=0.95, zorder=3,
    )
    ax.add_patch(patch)
    ax.text(cx, cy, text, ha="center", va="center", fontsize=fs, color=fg, fontweight="bold", zorder=4)


def draw_parallelogram(ax, cx, cy, w, h, text, skew=4.5, edge=NAVY, bg=NAVY_BG, fg=CHARCOAL, fs=6.8):
    hw, hh = w / 2.0, h / 2.0
    verts = [
        (cx - hw + skew, cy + hh),
        (cx + hw + skew, cy + hh),
        (cx + hw - skew, cy - hh),
        (cx - hw - skew, cy - hh),
    ]
    poly = mpatches.Polygon(verts, closed=True, facecolor=bg, edgecolor=edge, linewidth=0.95, zorder=3)
    ax.add_patch(poly)
    ax.text(cx, cy, text, ha="center", va="center", fontsize=fs, color=fg, linespacing=1.25, zorder=4)


def draw_rect(ax, cx, cy, w, h, text, edge=NAVY, bg="white", fg=CHARCOAL, fs=6.8, bold=False):
    rect = mpatches.Rectangle(
        (cx - w / 2.0, cy - h / 2.0), w, h,
        facecolor=bg, edgecolor=edge, linewidth=0.90, zorder=3,
    )
    ax.add_patch(rect)
    ax.text(
        cx, cy, text, ha="center", va="center", fontsize=fs, color=fg,
        fontweight="bold" if bold else "normal", linespacing=1.28, zorder=4,
    )


def draw_diamond(ax, cx, cy, w, h, text, edge=VERMILION, bg=VERMILION_BG, fg=CHARCOAL, fs=6.6):
    hw, hh = w / 2.0, h / 2.0
    verts = [
        (cx, cy + hh),
        (cx + hw, cy),
        (cx, cy - hh),
        (cx - hw, cy),
    ]
    poly = mpatches.Polygon(verts, closed=True, facecolor=bg, edgecolor=edge, linewidth=0.95, zorder=3)
    ax.add_patch(poly)
    ax.text(cx, cy, text, ha="center", va="center", fontsize=fs, color=fg, linespacing=1.22, zorder=4)


def draw_arrow(ax, pts, color=ARROW, lw=0.88, ls="-", label=None, label_pos=None, label_color=None):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    if len(pts) > 2:
        ax.plot(xs[:-1], ys[:-1], color=color, linewidth=lw, linestyle=ls, zorder=2)
    ax.annotate(
        "", xy=pts[-1], xytext=pts[-2],
        arrowprops=dict(
            arrowstyle="-|>,head_length=0.38,head_width=0.20",
            color=color, lw=lw, ls=ls, shrinkA=0, shrinkB=0,
        ),
        zorder=2,
    )
    if label and label_pos is not None:
        ax.text(
            label_pos[0], label_pos[1], label,
            ha="center", va="center", fontsize=6.6,
            color=label_color or color,
            bbox=dict(facecolor="white", edgecolor="none", alpha=0.90, pad=0.6),
            zorder=5,
        )


def generate_flowchart(out_dir, lang="zh", dpi=600, formats=("png", "pdf", "svg")):
    apply_thesis_style(lang=lang, verbose=True)
    t = TEXTS[lang]

    # Logical canvas in mm: 148 mm wide x 204 mm tall (fits cleanly on A4 thesis page)
    W, H = 148.0, 204.0
    CX = 74.0
    fig = plt.figure(figsize=(FIG_FULL_W, H * MM_TO_IN))
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    ax.set_xlim(0.0, W)
    ax.set_ylim(0.0, H)
    ax.axis("off")

    # 1. Start (Stadium)
    y_start = 197.5
    draw_stadium(ax, CX, y_start, 78.0, 8.2, t["start"], edge=CHARCOAL, bg=GRAY_BG)

    # 2. Input (Parallelogram)
    y_in = 183.5
    draw_parallelogram(ax, CX, y_in, 128.0, 9.6, t["input"], skew=3.6, edge=NAVY, bg=NAVY_BG, fs=6.6)
    draw_arrow(ax, [(CX, y_start - 4.1), (CX, y_in + 4.8)])

    # 3. IMU & Radar Delay Comp (Rectangle)
    y_imu = 168.5
    draw_rect(ax, CX, y_imu, 126.0, 9.4, t["imu_proc"], edge=NAVY, bg="white", fs=6.8)
    draw_arrow(ax, [(CX, y_in - 4.8), (CX, y_imu + 4.7)])

    # 4. Decision 1: Radar Multipath & Chi2 Gate (Diamond)
    y_d1 = 150.5
    d1_w, d1_h = 66.0, 15.5
    draw_diamond(ax, CX, y_d1, d1_w, d1_h, t["dec_radar"], edge=NAVY, bg=NAVY_BG, fs=6.5)
    draw_arrow(ax, [(CX, y_imu - 4.7), (CX, y_d1 + d1_h / 2.0)])

    # Branches of Decision 1
    y_b1 = 132.5
    x_l1, x_r1 = 40.5, 108.5
    draw_rect(ax, x_l1, y_b1, 68.0, 11.2, t["joint_ieskf"], edge=VERMILION, bg=VERMILION_BG, fs=6.5)
    draw_rect(ax, x_r1, y_b1, 56.0, 11.2, t["lidar_only"], edge=NAVY, bg="white", fs=6.5)
    draw_arrow(ax, [(CX - d1_w / 2.0, y_d1), (x_l1, y_d1), (x_l1, y_b1 + 5.6)],
               color=VERMILION, label=t["yes"], label_pos=(36.0, y_d1 + 2.6), label_color=VERMILION)
    draw_arrow(ax, [(CX + d1_w / 2.0, y_d1), (x_r1, y_d1), (x_r1, y_b1 + 5.6)],
               color=NAVY, label=t["no"], label_pos=(113.0, y_d1 + 2.6), label_color=NAVY)

    # 5. body_kinematics (Rectangle)
    y_bk = 115.5
    draw_rect(ax, CX, y_bk, 126.0, 10.6, t["body_kin"], edge=NAVY, bg=NAVY_BG, fs=6.6)
    draw_arrow(ax, [(x_l1, y_b1 - 5.6), (x_l1, 123.6), (CX, 123.6), (CX, y_bk + 5.3)], color=ARROW)
    ax.plot([x_r1, x_r1, CX], [y_b1 - 5.6, 123.6, 123.6], color=ARROW, lw=0.88, zorder=2)

    # 6. Decision 2: Loop Closure (Diamond)
    y_d2 = 97.5
    d2_w, d2_h = 64.0, 15.0
    draw_diamond(ax, CX, y_d2, d2_w, d2_h, t["dec_loop"], edge=VERMILION, bg=VERMILION_BG, fs=6.5)
    draw_arrow(ax, [(CX, y_bk - 5.3), (CX, y_d2 + d2_h / 2.0)])

    # Branches of Decision 2
    y_b2 = 80.5
    x_l2, x_r2 = 40.5, 108.5
    draw_rect(ax, x_l2, y_b2, 62.0, 10.4, t["loop_opt"], edge=VERMILION, bg=VERMILION_BG, fs=6.5)
    draw_rect(ax, x_r2, y_b2, 58.0, 10.4, t["no_loop"], edge=NAVY, bg="white", fs=6.5)
    draw_arrow(ax, [(CX - d2_w / 2.0, y_d2), (x_l2, y_d2), (x_l2, y_b2 + 5.2)],
               color=VERMILION, label=t["yes"], label_pos=(36.5, y_d2 + 2.6), label_color=VERMILION)
    draw_arrow(ax, [(CX + d2_w / 2.0, y_d2), (x_r2, y_d2), (x_r2, y_b2 + 5.2)],
               color=NAVY, label=t["no"], label_pos=(112.5, y_d2 + 2.6), label_color=NAVY)

    # 7. Goal Bridge + EGO-Planner (two stacked rectangles)
    y_gb = 64.2
    draw_rect(ax, CX, y_gb, 126.0, 10.2, t["goal_bridge"], edge=VERMILION, bg="white", fs=6.6)
    draw_arrow(ax, [(x_l2, y_b2 - 5.2), (x_l2, 72.0), (CX, 72.0), (CX, y_gb + 5.1)], color=ARROW)
    ax.plot([x_r2, x_r2, CX], [y_b2 - 5.2, 72.0, 72.0], color=ARROW, lw=0.88, zorder=2)

    y_ego = 49.5
    draw_rect(ax, CX, y_ego, 126.0, 10.4, t["ego_plan"], edge=NAVY, bg=NAVY_BG, fs=6.6)
    draw_arrow(ax, [(CX, y_gb - 5.1), (CX, y_ego + 5.2)])

    # 8. Decision 3: 4-Way ToF Safety Zone (Diamond)
    y_d3 = 31.8
    d3_w, d3_h = 58.0, 14.4
    draw_diamond(ax, CX, y_d3, d3_w, d3_h, t["dec_tof"], edge=EMERALD, bg=EMERALD_BG, fs=6.5)
    draw_arrow(ax, [(CX, y_ego - 5.2), (CX, y_d3 + d3_h / 2.0)])

    # Branches of Decision 3 (placed symmetrically left/right of diamond -> clean!)
    # Actually place branches below diamond at y_b3 = 18.0? No, we need room for Output & End!
    # Put Left/Right process boxes BESIDE Decision 3? Wait: 148 mm wide, diamond is 54 mm wide -> left 47 mm, right 47 mm!
    # Even cleaner: shrink vertical spacing slightly so everything fits comfortably in H = 224 mm!
    plt.close(fig)

    # Rebuild with generous vertical height H = 226 mm (fits nicely on 1 A4 page: 148 mm x 226 mm!)
    H = 226.0
    fig = plt.figure(figsize=(FIG_FULL_W, H * MM_TO_IN))
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    ax.set_xlim(0.0, W)
    ax.set_ylim(0.0, H)
    ax.axis("off")

    # 1. Start (Stadium)
    y_start = 220.0
    draw_stadium(ax, CX, y_start, 78.0, 8.0, t["start"], edge=CHARCOAL, bg=GRAY_BG, fs=7.4)

    # 2. Input (Parallelogram)
    y_in = 206.5
    draw_parallelogram(ax, CX, y_in, 128.0, 9.2, t["input"], skew=3.4, edge=NAVY, bg=NAVY_BG, fs=6.5)
    draw_arrow(ax, [(CX, y_start - 4.0), (CX, y_in + 4.6)])

    # 3. IMU & Radar Delay Comp (Rectangle)
    y_imu = 192.0
    draw_rect(ax, CX, y_imu, 126.0, 9.0, t["imu_proc"], edge=NAVY, bg="white", fs=6.7)
    draw_arrow(ax, [(CX, y_in - 4.6), (CX, y_imu + 4.5)])

    # 4. Decision 1: Radar Gate (Diamond)
    y_d1 = 174.5
    d1_w, d1_h = 66.0, 15.0
    draw_diamond(ax, CX, y_d1, d1_w, d1_h, t["dec_radar"], edge=NAVY, bg=NAVY_BG, fs=6.5)
    draw_arrow(ax, [(CX, y_imu - 4.5), (CX, y_d1 + d1_h / 2.0)])

    y_b1 = 157.5
    x_l1, x_r1 = 39.5, 109.5
    draw_rect(ax, x_l1, y_b1, 66.0, 10.6, t["joint_ieskf"], edge=VERMILION, bg=VERMILION_BG, fs=6.4)
    draw_rect(ax, x_r1, y_b1, 55.0, 10.6, t["lidar_only"], edge=NAVY, bg="white", fs=6.4)
    draw_arrow(ax, [(CX - d1_w / 2.0, y_d1), (x_l1, y_d1), (x_l1, y_b1 + 5.3)],
               color=VERMILION, label=t["yes"], label_pos=(36.0, y_d1 + 2.5), label_color=VERMILION)
    draw_arrow(ax, [(CX + d1_w / 2.0, y_d1), (x_r1, y_d1), (x_r1, y_b1 + 5.3)],
               color=NAVY, label=t["no"], label_pos=(113.5, y_d1 + 2.5), label_color=NAVY)

    # 5. body_kinematics (Rectangle)
    y_bk = 141.0
    draw_rect(ax, CX, y_bk, 126.0, 10.2, t["body_kin"], edge=NAVY, bg=NAVY_BG, fs=6.5)
    draw_arrow(ax, [(x_l1, y_b1 - 5.3), (x_l1, 149.0), (CX, 149.0), (CX, y_bk + 5.1)], color=ARROW)
    ax.plot([x_r1, x_r1, CX], [y_b1 - 5.3, 149.0, 149.0], color=ARROW, lw=0.88, zorder=2)

    # 6. Decision 2: Loop Closure (Diamond)
    y_d2 = 123.5
    d2_w, d2_h = 64.0, 14.6
    draw_diamond(ax, CX, y_d2, d2_w, d2_h, t["dec_loop"], edge=VERMILION, bg=VERMILION_BG, fs=6.5)
    draw_arrow(ax, [(CX, y_bk - 5.1), (CX, y_d2 + d2_h / 2.0)])

    y_b2 = 107.0
    x_l2, x_r2 = 39.5, 109.5
    draw_rect(ax, x_l2, y_b2, 62.0, 10.0, t["loop_opt"], edge=VERMILION, bg=VERMILION_BG, fs=6.4)
    draw_rect(ax, x_r2, y_b2, 57.0, 10.0, t["no_loop"], edge=NAVY, bg="white", fs=6.4)
    draw_arrow(ax, [(CX - d2_w / 2.0, y_d2), (x_l2, y_d2), (x_l2, y_b2 + 5.0)],
               color=VERMILION, label=t["yes"], label_pos=(36.0, y_d2 + 2.5), label_color=VERMILION)
    draw_arrow(ax, [(CX + d2_w / 2.0, y_d2), (x_r2, y_d2), (x_r2, y_b2 + 5.0)],
               color=NAVY, label=t["no"], label_pos=(113.5, y_d2 + 2.5), label_color=NAVY)

    # 7. Goal Bridge & EGO-Planner (Rectangles)
    y_gb = 91.0
    draw_rect(ax, CX, y_gb, 126.0, 9.8, t["goal_bridge"], edge=VERMILION, bg="white", fs=6.5)
    draw_arrow(ax, [(x_l2, y_b2 - 5.0), (x_l2, 98.8), (CX, 98.8), (CX, y_gb + 4.9)], color=ARROW)
    ax.plot([x_r2, x_r2, CX], [y_b2 - 5.0, 98.8, 98.8], color=ARROW, lw=0.88, zorder=2)

    y_ego = 76.5
    draw_rect(ax, CX, y_ego, 126.0, 10.0, t["ego_plan"], edge=NAVY, bg=NAVY_BG, fs=6.5)
    draw_arrow(ax, [(CX, y_gb - 4.9), (CX, y_ego + 5.0)])

    # 8. Decision 3: 4-Way ToF Safety Zone (Diamond)
    y_d3 = 59.0
    d3_w, d3_h = 62.0, 14.4
    draw_diamond(ax, CX, y_d3, d3_w, d3_h, t["dec_tof"], edge=EMERALD, bg=EMERALD_BG, fs=6.5)
    draw_arrow(ax, [(CX, y_ego - 5.0), (CX, y_d3 + d3_h / 2.0)])

    y_b3 = 42.5
    x_l3, x_r3 = 39.5, 109.5
    draw_rect(ax, x_l3, y_b3, 66.0, 10.2, t["tof_clamp"], edge=EMERALD, bg=EMERALD_BG, fs=6.4)
    draw_rect(ax, x_r3, y_b3, 56.0, 10.2, t["tof_pass"], edge=NAVY, bg="white", fs=6.4)
    draw_arrow(ax, [(CX - d3_w / 2.0, y_d3), (x_l3, y_d3), (x_l3, y_b3 + 5.1)],
               color=EMERALD, label=t["yes"], label_pos=(36.0, y_d3 + 2.5), label_color=EMERALD)
    draw_arrow(ax, [(CX + d3_w / 2.0, y_d3), (x_r3, y_d3), (x_r3, y_b3 + 5.1)],
               color=NAVY, label=t["no"], label_pos=(113.5, y_d3 + 2.5), label_color=NAVY)

    # 9. Final Output (Parallelogram)
    y_out = 26.2
    draw_parallelogram(ax, CX, y_out, 130.0, 9.6, t["output"], skew=3.4, edge=CHARCOAL, bg="#FAFAFC", fs=6.3)
    draw_arrow(ax, [(x_l3, y_b3 - 5.1), (x_l3, 34.2), (CX, 34.2), (CX, y_out + 4.8)], color=ARROW)
    ax.plot([x_r3, x_r3, CX], [y_b3 - 5.1, 34.2, 34.2], color=ARROW, lw=0.88, zorder=2)

    # 10. End / Cycle Loop (Stadium) + subtle left feedback loop arrow to Input
    y_end = 12.2
    draw_stadium(ax, CX, y_end, 106.0, 8.0, t["end"], edge=CHARCOAL, bg=GRAY_BG, fs=6.8)
    draw_arrow(ax, [(CX, y_out - 4.8), (CX, y_end + 4.0)])

    # Feedback loop dashed line on the far left (x = 3.2) back to Input
    draw_arrow(ax, [(CX - 53.0, y_end), (3.0, y_end), (3.0, y_in), (CX - 64.0 + 3.4, y_in)],
               color="#6E7785", lw=0.75, ls="--")

    # Compact GB/T 1526 Symbol Legend at bottom (y = 3.2)
    ly = 3.2
    # Stadium icon
    draw_stadium(ax, 24.0, ly, 8.5, 3.6, "", edge=CHARCOAL, bg=GRAY_BG)
    ax.text(29.5, ly, t["leg_term"], ha="left", va="center", fontsize=6.5, color=CHARCOAL)
    # Parallelogram icon
    draw_parallelogram(ax, 53.5, ly, 8.5, 3.6, "", skew=1.4, edge=NAVY, bg=NAVY_BG)
    ax.text(59.8, ly, t["leg_io"], ha="left", va="center", fontsize=6.5, color=CHARCOAL)
    # Rectangle icon
    draw_rect(ax, 88.0, ly, 8.5, 3.6, "", edge=NAVY, bg="white")
    ax.text(93.5, ly, t["leg_proc"], ha="left", va="center", fontsize=6.5, color=CHARCOAL)
    # Diamond icon
    draw_diamond(ax, 117.0, ly, 9.5, 4.4, "", edge=VERMILION, bg=VERMILION_BG)
    ax.text(123.0, ly, t["leg_dec"], ha="left", va="center", fontsize=6.5, color=CHARCOAL)

    saved = save_thesis_figure(fig, os.path.join(out_dir, "00_system_architecture_flowchart"), dpi=dpi, formats=formats)
    plt.close(fig)
    print("Saved standard flowchart: " + ", ".join(f"{k.upper()}={os.path.basename(v)}" for k, v in saved.items()))
    return saved


def main():
    parser = argparse.ArgumentParser(description="Generate GB/T 1526 standard flowchart (PDF, SVG, 600 DPI PNG).")
    parser.add_argument(
        "--out-dir",
        default="/home/orangepi/MyWorks/test/integration/mid360_reve/report/system_architecture",
    )
    parser.add_argument("--lang", choices=["zh", "en"], default="zh")
    parser.add_argument("--dpi", type=int, default=600)
    args = parser.parse_args()
    generate_flowchart(args.out_dir, lang=args.lang, dpi=args.dpi)


if __name__ == "__main__":
    main()
