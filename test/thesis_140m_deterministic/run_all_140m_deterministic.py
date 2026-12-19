#!/usr/bin/env python3
"""
使用 100% 确定性满速（~5.5x）离线读包模式，在 140 m 实飞新隧道包上
一次性串行重跑 6.2.4 主对比 + 6.2.5 全套 8 组消融实验，并汇总出统一论文风格图表。
全部结果保存在独立目录：/home/orangepi/MyWorks/test/thesis_140m_deterministic/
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
import numpy as np
import rosbag

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

sys.path.insert(0, "/home/orangepi/MyWorks/test/integration/mid360_reve/scripts")
from thesis_plot_style import apply_thesis_style

BAG_IN = "/home/orangepi/MyWorks/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_140m_20261218_201930.bag"
OUT_ROOT = "/home/orangepi/MyWorks/test/thesis_140m_deterministic"
RUNS_DIR = os.path.join(OUT_ROOT, "runs")
FIG_DIR = os.path.join(OUT_ROOT, "figures")
os.makedirs(RUNS_DIR, exist_ok=True)
os.makedirs(FIG_DIR, exist_ok=True)

ROSCONSOLE_CFG = "/tmp/rosconsole_fastlio_debug.conf"
with open(ROSCONSOLE_CFG, "w") as f:
    f.write("log4j.logger.ros=INFO\nlog4j.logger.ros.fast_lio_global=DEBUG\n")

SETUP = "source /opt/ros/noetic/setup.bash && source /home/orangepi/MyWorks/devel/setup.bash"
M624_REF = json.load(open("/home/orangepi/MyWorks/test/thesis_experiments/6.2.4_tunnel_localization_gt/metrics.json"))
MARKERS_REF = M624_REF["markers"]

EXPERIMENTS = [
    ("pure_lio",     "纯 LIO",     ["rosparam set /radar/radar_en false"]),
    ("joint_ieskf",  "本文完整算法", ["rosparam set /radar/radar_en true"]),
    ("seq_update",   "序贯更新",   ["rosparam set /radar/radar_en true", "rosparam set /radar/joint_update_en false"]),
    ("degen_proj",   "退化轴投影", ["rosparam set /radar/radar_en true", "rosparam set /radar/degen_ratio_hi 0.35"]),
    ("cov_half",     "协方差减半", ["rosparam set /radar/radar_en true", "rosparam set /radar/covariance_scale 0.5"]),
    ("no_recovery",  "关鲁棒恢复", ["rosparam set /radar/radar_en true", "rosparam set /radar/robust_recovery_en false"]),
    ("no_isolation", "关增益隔离", ["rosparam set /radar/radar_en true", "rosparam set /radar/gain_isolation_en false"]),
    ("no_lever",     "关杆臂补偿", ["rosparam set /radar/radar_en true", "rosparam set /radar/extrinsic_T '[0.0, 0.0, 0.0]'"]),
]


def run_one_det(idx, name, overrides):
    port = 11680 + idx
    rdir = os.path.join(RUNS_DIR, name)
    os.makedirs(rdir, exist_ok=True)
    bag_out = os.path.join(rdir, "odom.bag")
    log_out = os.path.join(rdir, "laserMapping.log")

    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"
    env["OMP_NUM_THREADS"] = "1"
    env["ROSCONSOLE_CONFIG_FILE"] = ROSCONSOLE_CFG

    roscore = subprocess.Popen(
        ["bash", "-c", f"{SETUP} && roscore -p {port}"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(2.2)

    base_params = (
        f"{SETUP} && "
        f"rosparam load $(rospack find fast_lio_global)/config/mid360.yaml && "
        f"rosparam set /feature_extract_enable false && "
        f"rosparam set /point_filter_num 3 && "
        f"rosparam set /max_iteration 3 && "
        f"rosparam set /filter_size_surf 0.5 && "
        f"rosparam set /filter_size_map 0.5 && "
        f"rosparam set /cube_side_length 1000 && "
        f"rosparam set /runtime_pos_log_enable false && "
        f"rosparam set /pcd_save/pcd_save_en false && "
        f"rosparam set /offline_bag_path {BAG_IN}"
    )
    if overrides:
        base_params += " && " + " && ".join(overrides)
    subprocess.run(["bash", "-c", base_params], env=env, check=True)

    rec = subprocess.Popen(
        ["bash", "-c", f"{SETUP} && rosbag record -O {bag_out} /Odometry"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(1.5)

    t0 = time.time()
    log_f = open(log_out, "w")
    try:
        subprocess.run(
            ["bash", "-c", f"{SETUP} && rosrun fast_lio_global fastlio_mapping_global __name:=laserMapping"],
            env=env, stdout=log_f, stderr=subprocess.STDOUT, check=True
        )
        time.sleep(1.2)
    finally:
        for proc in [rec, roscore]:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            except Exception:
                pass
        for proc in [rec, roscore]:
            try:
                proc.wait(timeout=10)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        log_f.close()
        time.sleep(0.8)

    dt = time.time() - t0
    print(f"[{idx+1}/{len(EXPERIMENTS)}] {name} finished in {dt:.1f}s", flush=True)
    return bag_out, log_out, dt


def eval_run(name, label, bag_out, log_out, dt, ref_axis):
    t, p = [], []
    with rosbag.Bag(bag_out) as bag:
        t0 = None
        for _, msg, _ in bag.read_messages(topics=["/Odometry"]):
            ts = msg.header.stamp.to_sec()
            if t0 is None:
                t0 = ts
            pos = msg.pose.pose.position
            t.append(ts - t0)
            p.append([pos.x, pos.y, pos.z])
    t, p = np.array(t), np.array(p)
    closure = float(np.linalg.norm(p[-1] - p[0]))
    d3 = np.linalg.norm(p - p[0], axis=1)
    axis = ref_axis if ref_axis is not None else ((p[d3.argmax()] - p[0]) / max(1e-9, d3.max()))
    s = (p - p[0]) @ axis

    errs = []
    for mk in MARKERS_REF:
        mask = (t >= mk["t_start_s"]) & (t <= mk["t_end_s"])
        sm = float(np.median(s[mask])) if mask.any() else float(np.interp(mk["t_mid_s"], t, s))
        errs.append(sm - mk["true_axial_m"])
    errs = np.array(errs)

    # Parse chi2 & max consecutive reject
    txt = open(log_out, errors="ignore").read()
    chi_all, n_acc, n_rej, cur_rej, max_rej = [], 0, 0, 0, 0
    for line in txt.splitlines():
        m = re.search(r"chi2=([0-9.]+)", line)
        if not m:
            continue
        c = float(m.group(1))
        if "accepted" in line.lower():
            chi_all.append(c); n_acc += 1; cur_rej = 0
        elif "rejected" in line.lower():
            chi_all.append(c); n_rej += 1; cur_rej += 1
            if cur_rej > max_rej:
                max_rej = cur_rej

    n_tot = n_acc + n_rej
    return {
        "name": name,
        "label": label,
        "elapsed_s": round(dt, 1),
        "frames": int(len(t)),
        "closure_3d_m": round(closure, 3),
        "drift_140m_pct": round(closure / 140.0 * 100.0, 2),
        "peak_axial_m": round(float(s.max()), 3),
        "marker_rmse_m": round(float(np.sqrt(np.mean(errs ** 2))), 3),
        "marker_max_err_m": round(float(np.max(np.abs(errs))), 3),
        "chi2_pass_pct": round(n_acc / n_tot * 100.0, 2) if n_tot else None,
        "chi2_median": round(float(np.median(chi_all)), 2) if chi_all else None,
        "max_consec_reject": int(max_rej) if n_tot else None,
        "axis": axis.tolist(),
    }, errs


def main():
    # Copy 3.1.3 and 6.2.6 (already run on 140m bag) into this folder for completeness
    for sub in ["3.1.3_geometry_degeneracy", "6.2.6_loop_rep105"]:
        src = os.path.join("/home/orangepi/MyWorks/test/thesis_experiments", sub)
        dst = os.path.join(OUT_ROOT, sub)
        if os.path.exists(src):
            shutil.copytree(src, dst, dirs_exist_ok=True)

    raw_outputs = {}
    for idx, (name, label, overrides) in enumerate(EXPERIMENTS):
        raw_outputs[name] = (label, *run_one_det(idx, name, overrides))

    # Determine reference tunnel axis from joint_ieskf
    _, bag_j, log_j, dt_j = raw_outputs["joint_ieskf"]
    res_j, errs_j = eval_run("joint_ieskf", "本文完整算法", bag_j, log_j, dt_j, None)
    ref_axis = np.array(res_j["axis"])

    summary_rows = []
    all_errs = {}
    for name, label, _ in EXPERIMENTS:
        _, b_out, l_out, dt = raw_outputs[name]
        if name == "joint_ieskf":
            res, errs = res_j, errs_j
        else:
            res, errs = eval_run(name, label, b_out, l_out, dt, ref_axis)
        summary_rows.append(res)
        all_errs[name] = errs.tolist()

    with open(os.path.join(OUT_ROOT, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump({"bag": os.path.basename(BAG_IN), "deterministic": True, "runs": summary_rows}, f, ensure_ascii=False, indent=2)

    # Plot unified thesis-style Cleveland dotplot for all 8 deterministic runs (matching Fig 6.10)
    apply_thesis_style("zh")
    CJK_FONT = os.path.expanduser("~/.local/share/fonts/NotoSerifCJKsc-Regular.otf")
    fp = lambda s=9.5: FontProperties(fname=CJK_FONT, size=s)
    NAVY, BRICK, GRID = "#1B3F6B", "#C0451E", "#D0D7DE"

    fig, axes = plt.subplots(1, 3, figsize=(6.2, 3.3), sharey=True)
    fig.patch.set_facecolor("white")
    y_pos = np.arange(len(summary_rows))[::-1]
    labels = [r["label"] for r in summary_rows]

    panels = [
        ("3D 闭合差 (m，对数)", [r["closure_3d_m"] for r in summary_rows], True, "{:.2f}"),
        ("29点沿程 RMSE (m)", [r["marker_rmse_m"] for r in summary_rows], True, "{:.2f}"),
        ("卡方通过率 (%)", [r["chi2_pass_pct"] for r in summary_rows], False, "{:.2f}"),
    ]
    for ax, (title, vals, is_log, fmt) in zip(axes, panels):
        for y, v, r in zip(y_pos, vals, summary_rows):
            if v is None:
                ax.text(85, y, "—", va="center", ha="center", color="#888888", fontsize=9.0)
                continue
            is_best = (r["name"] == "joint_ieskf")
            c = BRICK if is_best else NAVY
            mk = "D" if is_best else "o"
            ax.scatter([v], [y], color=c, marker=mk, s=40, zorder=5)
            txt = fmt.format(v)
            if is_log:
                ax.text(v * 1.25 if v < 100 else v * 0.72, y, txt,
                        va="center", ha="left" if v < 100 else "right", fontsize=8.0, color=c)
            else:
                ax.text(v - 1.5 if v > 85 else v + 1.5, y, txt,
                        va="center", ha="right" if v > 85 else "left", fontsize=8.0, color=c)
        if is_log:
            ax.set_xscale("log")
        ax.grid(True, axis="x", linestyle="--", color=GRID, linewidth=0.65, alpha=0.9)
        ax.set_axisbelow(True)
        for sp in ["top", "right", "left"]:
            ax.spines[sp].set_visible(False)
        ax.spines["bottom"].set_linewidth(1.05)
        ax.tick_params(axis="y", length=0)
        ax.tick_params(axis="x", direction="out", length=3.5, width=1.0)
        ax.set_xlabel(title, fontproperties=fp(9.0), labelpad=4)

    axes[0].set_yticks(y_pos)
    axes[0].set_yticklabels(labels, fontproperties=fp(9.0))
    plt.tight_layout(w_pad=0.9)
    for ext in ["png", "svg", "pdf"]:
        fig.savefig(os.path.join(FIG_DIR, f"01_140m_all8_deterministic_ablation.{ext}"),
                    dpi=600, bbox_inches="tight", facecolor="white")
    plt.close(fig)

    # Write SUMMARY.md
    lines = [
        "# 140 m 实飞隧道包 100% 确定性满速（~5.5x）全套消融与定位汇总\n",
        f"- 数据包：`{os.path.basename(BAG_IN)}`（真实总路程 `140.0 m`，29 个 5 m 标记点）",
        "- 运行模式：`offline_bag_path` 单线程同步读包 + `OMP_NUM_THREADS=1`（100% 确定性复现）\n",
        "| 实验组 | 3D 闭合差 (m) | 相对 140 m 漂移率 | 29点沿程 RMSE (m) | 最大沿程误差 (m) | 卡方通过率 (%) | 中位 NIS | 最大连续拒收帧 |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for r in summary_rows:
        cp = f"{r['chi2_pass_pct']:.2f}%" if r["chi2_pass_pct"] is not None else "—"
        cm = f"{r['chi2_median']:.2f}" if r["chi2_median"] is not None else "—"
        mr = str(r["max_consec_reject"]) if r["max_consec_reject"] is not None else "—"
        lines.append(
            f"| {r['label']} | {r['closure_3d_m']:.3f} | {r['drift_140m_pct']:.2f}% | "
            f"{r['marker_rmse_m']:.3f} | {r['marker_max_err_m']:.3f} | {cp} | {cm} | {mr} |"
        )
    summary_txt = "\n".join(lines) + "\n"
    with open(os.path.join(OUT_ROOT, "SUMMARY.md"), "w", encoding="utf-8") as f:
        f.write(summary_txt)
    print("\n" + summary_txt)


if __name__ == "__main__":
    main()
