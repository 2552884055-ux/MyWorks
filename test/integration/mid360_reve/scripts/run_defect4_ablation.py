#!/usr/bin/env python3
"""Run and analyze Major Defect 4 ablations strictly sequentially at 1.0x real-time on 213601.

Groups:
  1. full          : default Joint IESKF (control group)
  2. no_recovery   : radar/robust_recovery_en = false
  3. no_isolation  : radar/gain_isolation_en = false
  4. no_lever      : radar/extrinsic_T = [0.0, 0.0, 0.0]
  5. sysbias_full  : default Joint IESKF on 50-55 s +0.8 m/s systematic-bias bag
  6. sysbias_no_iso: gain_isolation_en = false on 50-55 s +0.8 m/s systematic-bias bag
"""

import csv
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time

import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = "/home/orangepi/MyWorks"
SCRIPT_DIR = os.path.join(REPO_ROOT, "test/integration/mid360_reve/scripts")
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from extract_experiment_data import load_odom_bag
from thesis_plot_style import (
    FIG_FULL_W,
    MM_TO_IN,
    THESIS_STYLE,
    apply_thesis_style,
    format_axes,
    save_thesis_figure,
    style_legend,
)

ORIG_BAG = os.path.join(REPO_ROOT, "src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_20261201_213601.bag")
SCRATCH = "/home/orangepi/.gemini/antigravity/brain/79bfbc1c-41ff-4ad9-8381-d51e306340ee/scratch/defect4"
BIAS_BAG = os.path.join(SCRATCH, "tunnel_213601_sysbias_08mps.bag")
MAT_OUT_SRC = os.path.join(REPO_ROOT, "src/FAST_LIO_GLOBAL/Log/mat_out.txt")

OUT_DIR = os.path.join(REPO_ROOT, "test/integration/mid360_reve/report/thesis_experiments/exp05_gating_isolation_ablation")
DATA_DIR = os.path.join(OUT_DIR, "data")
FIG_DIR = os.path.join(OUT_DIR, "figures")


def ros_env(port, rosconsole_cfg):
    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"
    env["DISABLE_ROS1_EOL_WARNINGS"] = "1"
    env["ROSCONSOLE_CONFIG_FILE"] = rosconsole_cfg
    return env


def run_ros_cmd(cmd, env, check=True):
    full = f"source /opt/ros/noetic/setup.bash && source {REPO_ROOT}/devel/setup.bash && {cmd}"
    return subprocess.run(["bash", "-lc", full], env=env, check=check,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def start_ros_proc(cmd, env, log_path):
    full = f"source /opt/ros/noetic/setup.bash && source {REPO_ROOT}/devel/setup.bash && exec {cmd}"
    lf = open(log_path, "w", encoding="utf-8")
    p = subprocess.Popen(["bash", "-lc", full], env=env, stdout=lf, stderr=subprocess.STDOUT,
                         preexec_fn=os.setsid)
    return p, lf


def stop_proc(p, lf, sig=signal.SIGINT, timeout=8.0):
    if p is None:
        return
    try:
        if p.poll() is None:
            os.killpg(os.getpgid(p.pid), sig)
            try:
                p.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                p.wait(timeout=3.0)
    except ProcessLookupError:
        pass
    if lf is not None:
        lf.close()


def run_single(name, bag_path, port, robust_rec=True, gain_iso=True, zero_lever=False):
    run_d = os.path.join(SCRATCH, f"run_{name}")
    os.makedirs(run_d, exist_ok=True)
    rosconsole_cfg = os.path.join(SCRATCH, "rosconsole_debug.conf")
    with open(rosconsole_cfg, "w", encoding="utf-8") as f:
        f.write("log4j.logger.ros=INFO\nlog4j.logger.ros.fast_lio_global=DEBUG\n")

    if os.path.exists(MAT_OUT_SRC):
        os.remove(MAT_OUT_SRC)

    env = ros_env(port, rosconsole_cfg)
    procs = []
    try:
        p_core, lf_core = start_ros_proc(f"roscore -p {port}", env, os.path.join(run_d, "roscore.log"))
        procs.append((p_core, lf_core))
        for _ in range(40):
            if run_ros_cmd("rosparam list", env, check=False).returncode == 0:
                break
            time.sleep(0.25)

        param_cmds = [
            "rosparam set /use_sim_time true",
            f"rosparam load {REPO_ROOT}/src/FAST_LIO_GLOBAL/config/mid360.yaml",
            "rosparam set /feature_extract_enable false",
            "rosparam set /point_filter_num 3",
            "rosparam set /max_iteration 3",
            "rosparam set /filter_size_surf 0.5",
            "rosparam set /filter_size_map 0.5",
            "rosparam set /cube_side_length 1000",
            "rosparam set /pcd_save/pcd_save_en false",
            "rosparam set /runtime_pos_log_enable true",
            "rosparam set /radar/radar_en true",
            "rosparam set /radar/joint_update_en true",
            "rosparam set /radar/frame_id mmwave_radar",
            f"rosparam set /radar/robust_recovery_en {'true' if robust_rec else 'false'}",
            f"rosparam set /radar/gain_isolation_en {'true' if gain_iso else 'false'}",
        ]
        if zero_lever:
            param_cmds.append("rosparam set /radar/extrinsic_T '[0.0, 0.0, 0.0]'")
        run_ros_cmd(" && ".join(param_cmds), env, check=True)

        p_lio, lf_lio = start_ros_proc(
            "rosrun fast_lio_global fastlio_mapping_global __name:=laserMapping",
            env, os.path.join(run_d, "laserMapping.log"),
        )
        procs.append((p_lio, lf_lio))
        time.sleep(2.5)

        out_bag = os.path.join(run_d, "output.bag")
        p_rec, lf_rec = start_ros_proc(
            f"rosbag record -O {out_bag} /Odometry",
            env, os.path.join(run_d, "record.log"),
        )
        procs.append((p_rec, lf_rec))
        time.sleep(1.5)

        run_ros_cmd(
            f"rosbag play --clock -r 1.0 {bag_path} --topics /livox/lidar /livox/imu /reve/velocity",
            env, check=True,
        )
        time.sleep(2.0)

        stop_proc(p_rec, lf_rec, sig=signal.SIGINT, timeout=10.0)
        procs.remove((p_rec, lf_rec))
        stop_proc(p_lio, lf_lio, sig=signal.SIGINT, timeout=10.0)
        procs.remove((p_lio, lf_lio))

        if os.path.exists(MAT_OUT_SRC):
            shutil.copy2(MAT_OUT_SRC, os.path.join(run_d, "mat_out.txt"))
        print(f"[Defect4] Completed {name} -> {run_d}")
    finally:
        for p, lf in reversed(procs):
            stop_proc(p, lf)
        time.sleep(1.0)
    return run_d


def parse_run(name, run_d):
    bag_path = os.path.join(run_d, "output.bag")
    log_path = os.path.join(run_d, "laserMapping.log")
    mat_path = os.path.join(run_d, "mat_out.txt")

    t_o, p_o, q_o, v_o, _ = load_odom_bag(bag_path)
    t0 = float(t_o[0])
    t_rel = t_o - t0
    dist_m = float(np.sum(np.linalg.norm(np.diff(p_o, axis=0), axis=1)))
    closure_m = float(np.linalg.norm(p_o[-1] - p_o[0]))
    drift_pct = closure_m / 170.4 * 100.0  # nominal 170.4 m round-trip

    # Parse ROS_DEBUG REVE lines with ROS sim timestamp
    # Format: [DEBUG] [wall, sim]: REVE velocity accepted/rejected: chi2=...
    re_line = re.compile(r"\[DEBUG\]\s*\[[0-9.]+,\s*([0-9.]+)\]:\s*REVE velocity\s+(accepted|rejected):\s*chi2=([0-9eE.+\-]+)(.*)")
    c_t, c_val, c_acc, c_hub, c_con = [], [], [], [], []
    if os.path.exists(log_path):
        with open(log_path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                m = re_line.search(line)
                if not m:
                    continue
                c_t.append(float(m.group(1)) - t0)
                acc = 1 if m.group(2) == "accepted" else 0
                c_acc.append(acc)
                c_val.append(float(m.group(3)))
                tail = m.group(4)
                c_hub.append(1 if "huber_recovery" in tail else 0)
                c_con.append(1 if "consistency_recovery" in tail else 0)
    c_t = np.array(c_t, dtype=float)
    c_val = np.array(c_val, dtype=float)
    c_acc = np.array(c_acc, dtype=int)
    c_hub = np.array(c_hub, dtype=int)
    c_con = np.array(c_con, dtype=int)

    # Max consecutive rejections
    max_consec_rej = 0
    cur_rej = 0
    for a in c_acc:
        if a == 0:
            cur_rej += 1
            if cur_rej > max_consec_rej:
                max_consec_rej = cur_rej
        else:
            cur_rej = 0

    # Turnaround segment (75-86 s) NIS
    m_turn = (c_t >= 75.0) & (c_t <= 86.0)
    turn_nis_med = float(np.median(c_val[m_turn])) if np.any(m_turn) else None
    turn_nis_p95 = float(np.percentile(c_val[m_turn], 95)) if np.any(m_turn) else None
    turn_pass_pct = float(np.mean(c_acc[m_turn] == 1) * 100.0) if np.any(m_turn) else None

    # Sysbias window (50-55 s) NIS & acceptance
    m_bias = (c_t >= 50.0) & (c_t <= 55.0)
    bias_total = int(np.sum(m_bias))
    bias_acc = int(np.sum(c_acc[m_bias] == 1)) if bias_total else 0
    bias_rej = bias_total - bias_acc
    bias_con = int(np.sum(c_con[m_bias] == 1)) if bias_total else 0
    bias_hub = int(np.sum(c_hub[m_bias] == 1)) if bias_total else 0

    # Parse mat_out.txt: col 0=t_rel, 1..3=euler(rad), 4..6=pos, 7..9=ext_eul, 10..12=ext_T, 13..15=vel, 16..18=bg, 19..21=ba, 22..24=grav
    mat_t, mat_eul_deg, mat_bg, mat_ba = [], [], [], []
    if os.path.exists(mat_path):
        with open(mat_path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                parts = line.strip().split()
                if len(parts) < 25:
                    continue
                try:
                    vals = [float(x) for x in parts[:25]]
                except ValueError:
                    continue
                mat_t.append(vals[0])
                mat_eul_deg.append(np.degrees(vals[1:4]))
                mat_bg.append(vals[16:19])
                mat_ba.append(vals[19:22])
    mat_t = np.array(mat_t, dtype=float)
    mat_eul_deg = np.array(mat_eul_deg, dtype=float) if mat_eul_deg else np.zeros((0, 3))
    mat_bg = np.array(mat_bg, dtype=float) if mat_bg else np.zeros((0, 3))
    mat_ba = np.array(mat_ba, dtype=float) if mat_ba else np.zeros((0, 3))

    bg_drift = float(np.max(np.linalg.norm(mat_bg - mat_bg[0], axis=1))) if len(mat_bg) > 1 else None
    ba_drift = float(np.max(np.linalg.norm(mat_ba - mat_ba[0], axis=1))) if len(mat_ba) > 1 else None
    rp_std_deg = float(np.mean(np.std(mat_eul_deg[:, :2], axis=0))) if len(mat_eul_deg) > 1 else None

    return {
        "name": name,
        "t_rel": t_rel, "p_o": p_o, "v_o": v_o,
        "c_t": c_t, "c_val": c_val, "c_acc": c_acc,
        "mat_t": mat_t, "mat_eul_deg": mat_eul_deg, "mat_bg": mat_bg, "mat_ba": mat_ba,
        "metrics": {
            "closure_3d_m": closure_m,
            "rel_drift_pct": drift_pct,
            "dist_m": dist_m,
            "chi2_total": int(len(c_val)),
            "chi2_accepted": int(np.sum(c_acc == 1)),
            "chi2_pass_rate_pct": float(np.mean(c_acc == 1) * 100.0) if len(c_val) else None,
            "chi2_median": float(np.median(c_val)) if len(c_val) else None,
            "huber_count": int(np.sum(c_hub == 1)),
            "consistency_recovery_count": int(np.sum(c_con == 1)),
            "max_consec_reject": int(max_consec_rej),
            "turn_75_86_nis_median": turn_nis_med,
            "turn_75_86_nis_p95": turn_nis_p95,
            "turn_75_86_pass_pct": turn_pass_pct,
            "bias_50_55_total": bias_total,
            "bias_50_55_accepted": bias_acc,
            "bias_50_55_rejected": bias_rej,
            "bias_50_55_consistency": bias_con,
            "bias_50_55_huber": bias_hub,
            "bg_max_drift_rads": bg_drift,
            "ba_max_drift_mps2": ba_drift,
            "roll_pitch_std_deg": rp_std_deg,
        },
    }


def main():
    os.makedirs(DATA_DIR, exist_ok=True)
    os.makedirs(FIG_DIR, exist_ok=True)

    specs = [
        ("full",           ORIG_BAG, 11551, True,  True,  False, "完整算法（默认）"),
        ("no_recovery",    ORIG_BAG, 11552, False, True,  False, "关闭鲁棒恢复"),
        ("no_isolation",   ORIG_BAG, 11553, True,  False, False, "关闭增益隔离"),
        ("no_lever",       ORIG_BAG, 11554, True,  True,  True,  "关闭杆臂补偿"),
        ("sysbias_full",   BIAS_BAG, 11555, True,  True,  False, "连续偏差+完整算法"),
        ("sysbias_no_iso", BIAS_BAG, 11556, True,  False, False, "连续偏差+关闭增益隔离"),
    ]

    replot = ("--replot-only" in sys.argv)
    results = {}
    for name, bag, port, rec, iso, zlev, cn in specs:
        run_d = os.path.join(SCRATCH, f"run_{name}")
        if not (replot and os.path.exists(os.path.join(run_d, "output.bag"))):
            run_single(name, bag, port, robust_rec=rec, gain_iso=iso, zero_lever=zlev)
        res = parse_run(name, run_d)
        res["cn"] = cn
        results[name] = res

    # Save lossless NPZ & CSV
    npz_data = {}
    for k, r in results.items():
        npz_data[f"{k}_t"] = r["t_rel"]
        npz_data[f"{k}_p"] = r["p_o"]
        npz_data[f"{k}_ct"] = r["c_t"]
        npz_data[f"{k}_cval"] = r["c_val"]
        npz_data[f"{k}_cacc"] = r["c_acc"]
        npz_data[f"{k}_mt"] = r["mat_t"]
        npz_data[f"{k}_bg"] = r["mat_bg"]
        npz_data[f"{k}_ba"] = r["mat_ba"]
        npz_data[f"{k}_eul"] = r["mat_eul_deg"]
    np.savez_compressed(os.path.join(DATA_DIR, "raw_data.npz"), **npz_data)

    metrics = {k: {"label": r["cn"], **r["metrics"]} for k, r in results.items()}
    with open(os.path.join(OUT_DIR, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump(metrics, f, indent=2, ensure_ascii=False)

    # ---------------- Figure 1: Gain isolation effect on IMU bias & attitude ----------------
    apply_thesis_style(lang="zh")
    fig, axes = plt.subplots(2, 1, figsize=(FIG_FULL_W, 96.0 * MM_TO_IN), sharex=True, facecolor="white")

    format_axes(axes[0])
    for k, sty, lbl in [
        ("full",           THESIS_STYLE["proposed"], "完整算法（开启增益隔离）"),
        ("no_isolation",   THESIS_STYLE["fastlio2"], "关闭增益隔离"),
        ("sysbias_no_iso", {"color": "#2E7D5B", "linestyle": "-.", "linewidth": 0.95}, "连续偏差 + 关闭增益隔离"),
    ]:
        r = results[k]
        if len(r["mat_ba"]) > 1:
            ba_d = np.linalg.norm(r["mat_ba"] - r["mat_ba"][0], axis=1)
            axes[0].plot(r["mat_t"], ba_d, **sty, label=lbl)
    axes[0].axvspan(50.0, 55.0, color="#F5D5C8", alpha=0.30, label="连续偏差注入窗 (50–55 s)")
    axes[0].set_ylabel("加计零偏漂移 $\\|\\Delta b_a\\|$ (m/s²)")
    axes[0].set_title("(a) 增益隔离对加速度计零偏漂移的抑制效果", loc="left", pad=3.5)
    style_legend(axes[0], loc="upper left", ncol=2)

    format_axes(axes[1])
    for k, sty, lbl in [
        ("full",           THESIS_STYLE["proposed"], "完整算法（开启增益隔离）"),
        ("no_isolation",   THESIS_STYLE["fastlio2"], "关闭增益隔离"),
        ("sysbias_no_iso", {"color": "#2E7D5B", "linestyle": "-.", "linewidth": 0.95}, "连续偏差 + 关闭增益隔离"),
    ]:
        r = results[k]
        if len(r["mat_bg"]) > 1:
            bg_d = np.linalg.norm(r["mat_bg"] - r["mat_bg"][0], axis=1) * 1000.0
            axes[1].plot(r["mat_t"], bg_d, **sty, label=lbl)
    axes[1].axvspan(50.0, 55.0, color="#F5D5C8", alpha=0.30)
    axes[1].set_xlabel("时间 (s)")
    axes[1].set_ylabel("陀螺零偏漂移 $\\|\\Delta b_g\\|$ (mrad/s)")
    axes[1].set_title("(b) 增益隔离对陀螺仪零偏漂移的抑制效果", loc="left", pad=3.5)
    style_legend(axes[1], loc="upper left", ncol=2)

    fig.tight_layout(h_pad=0.7)
    save_thesis_figure(fig, os.path.join(FIG_DIR, "01_gating_isolation_bias_att"))
    plt.close(fig)

    # ---------------- Figure 2: Lever-arm turnaround NIS & Systematic-bias response ----------------
    fig, axes = plt.subplots(1, 2, figsize=(FIG_FULL_W, 68.0 * MM_TO_IN), facecolor="white")

    # (a) Turnaround 75-86 s NIS: full vs no_lever
    ax1 = axes[0]
    format_axes(ax1)
    for k, sty, lbl in [
        ("no_lever", THESIS_STYLE["fastlio2"], f"关闭杆臂补偿 (中位={results['no_lever']['metrics']['turn_75_86_nis_median']:.2f})"),
        ("full",     THESIS_STYLE["proposed"], f"开启杆臂补偿 (中位={results['full']['metrics']['turn_75_86_nis_median']:.2f})"),
    ]:
        r = results[k]
        m = (r["c_t"] >= 75.0) & (r["c_t"] <= 86.0)
        ax1.plot(r["c_t"][m], r["c_val"][m], **sty, label=lbl)
    ax1.axhline(16.0, **THESIS_STYLE["threshold"], label="门限 $\\chi^2=16$")
    ax1.set_yscale("log")
    ax1.set_ylim(0.1, 200.0)
    ax1.set_xlabel("隧道掉头段时刻 (s)")
    ax1.set_ylabel("NIS ($\\chi^2$)")
    ax1.set_title("(a) 掉头转弯段 (75–86 s) 杆臂补偿消融", loc="left", pad=3.5)
    style_legend(ax1, loc="upper right")

    # (b) Systematic-bias injection 45-62 s NIS
    ax2 = axes[1]
    format_axes(ax2)
    r_sf = results["sysbias_full"]
    r_sn = results["sysbias_no_iso"]
    m1 = (r_sf["c_t"] >= 45.0) & (r_sf["c_t"] <= 62.0)
    m2 = (r_sn["c_t"] >= 45.0) & (r_sn["c_t"] <= 62.0)
    ax2.plot(r_sn["c_t"][m2], r_sn["c_val"][m2], **THESIS_STYLE["fastlio2"], label="关闭增益隔离")
    ax2.plot(r_sf["c_t"][m1], r_sf["c_val"][m1], **THESIS_STYLE["proposed"], label="完整算法")
    ax2.axvspan(50.0, 55.0, color="#F5D5C8", alpha=0.35, label="注入 +0.8 m/s")
    ax2.axhline(16.0, **THESIS_STYLE["threshold"], label="门限 $\\chi^2=16$")
    ax2.set_yscale("log")
    ax2.set_ylim(0.1, 500.0)
    ax2.set_xlabel("时间 (s)")
    ax2.set_ylabel("NIS ($\\chi^2$)")
    ax2.set_title("(b) 连续系统性偏差 (50–55 s) 响应对比", loc="left", pad=3.5)
    style_legend(ax2, loc="upper right")

    fig.tight_layout(w_pad=0.8)
    save_thesis_figure(fig, os.path.join(FIG_DIR, "02_lever_arm_and_sysbias"))
    plt.close(fig)

    # SUMMARY.md
    lines = [
        "# 异常观测门控、增益隔离与杆臂补偿专项消融报告（回应重大缺陷 4）",
        "",
        "全部 6 组实验均在真实 `213601` 隧道包上**严格串行 `1.0x` 实时回放**完成（统一算力、零并发干扰）。",
        "",
        "## 一、核心消融汇总表（可直接填入第 6.2.5 节三线表）",
        "",
        "| 实验组 | 3D 闭环差 (m) | 相对漂移率 | 卡方通过率 | 中位 NIS | 最大连续拒收帧 | 掉头段 (75–86 s) 中位 / P95 NIS | 最大零偏漂移 $\\|\\Delta b_g\\|$ (mrad/s) / $\\|\\Delta b_a\\|$ (m/s²) |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for name, _, _, _, _, _, cn in specs:
        m = results[name]["metrics"]
        bg_ms = m["bg_max_drift_rads"] * 1000.0 if m["bg_max_drift_rads"] is not None else float("nan")
        ba_v = m["ba_max_drift_mps2"] if m["ba_max_drift_mps2"] is not None else float("nan")
        lines.append(
            f"| {cn} | {m['closure_3d_m']:.3f} | {m['rel_drift_pct']:.2f}% | {m['chi2_pass_rate_pct']:.2f}% "
            f"| {m['chi2_median']:.2f} | {m['max_consec_reject']} 帧 "
            f"| {m['turn_75_86_nis_median']:.2f} / {m['turn_75_86_nis_p95']:.2f} "
            f"| {bg_ms:.2f} / {ba_v:.4f} |"
        )
    msf = results["sysbias_full"]["metrics"]
    msn = results["sysbias_no_iso"]["metrics"]
    lines.extend([
        "",
        "## 二、连续系统性测速偏差（`50–55 s` 注入 `+0.8 m/s`）边界分析",
        f"- 注入窗口共 `{msf['bias_50_55_total']}` 帧：完整算法拦截 `{msf['bias_50_55_rejected']}` 帧、通过 `{msf['bias_50_55_accepted']}` 帧（含自洽恢复 `{msf['bias_50_55_consistency']}` 帧、Huber `{msf['bias_50_55_huber']}` 帧），最终闭环差 `{msf['closure_3d_m']:.3f} m`；",
        f"- 关闭增益隔离时最终闭环差 `{msn['closure_3d_m']:.3f} m`，加计零偏漂移 `{msn['ba_max_drift_mps2']:.4f} m/s²` vs 完整算法 `{msf['ba_max_drift_mps2']:.4f} m/s²`。",
    ])
    with open(os.path.join(OUT_DIR, "SUMMARY.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    print("[Defect 4] ALL DONE! ->", OUT_DIR)
    for name, _, _, _, _, _, cn in specs:
        m = results[name]["metrics"]
        print(f"  {name:14s}: closure={m['closure_3d_m']:.3f}m, pass={m['chi2_pass_rate_pct']:.2f}%, max_rej={m['max_consec_reject']}, turn_nis={m['turn_75_86_nis_median']:.2f}")


if __name__ == "__main__":
    main()
