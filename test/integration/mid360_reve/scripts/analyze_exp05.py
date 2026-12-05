#!/usr/bin/env python3
"""Analyze and plot Exp 05 (tunnel key-module ablation & IMU delay compensation ablation)."""

import argparse
import csv
import json
import os
import sys

import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np
import rosbag
import yaml

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from analyze_exp03_exp04 import parse_radar_dbg
from extract_experiment_data import load_odom_bag, quat_to_rot
from thesis_plot_style import (
    FIG_FULL_W,
    MM_TO_IN,
    THESIS_STYLE,
    apply_thesis_style,
    format_axes,
    save_thesis_figure,
    style_legend,
)

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
REPORT_ROOT = os.path.join(REPO_ROOT, "test/integration/mid360_reve/report")
OUT_ROOT = os.path.join(REPORT_ROOT, "thesis_experiments_antigravity")


def eval_tunnel_run(run_dir, rv_t_use, rv_ax, axis_u, in_bag=None, cov_scale=1.0, use_radar=True):
    bag_path = os.path.join(run_dir, "output.bag")
    log_path = os.path.join(run_dir, "laserMapping.log")
    t, p, q, v, _ = load_odom_bag(bag_path)
    t_rel = t - t[0]
    dist_m = float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))
    closure_m = float(np.linalg.norm(p[-1] - p[0]))
    drift_pct = closure_m / max(dist_m, 1e-6) * 100.0

    m_out = (t_rel >= 40.0) & (t_rel <= 75.0)
    m_ret = (t_rel >= 85.0) & (t_rel <= 125.0)
    vel_ax = v @ axis_u
    rv_at_out = np.interp(t_rel[m_out], rv_t_use, rv_ax)
    rv_at_ret = np.interp(t_rel[m_ret], rv_t_use, rv_ax)
    bias_out = float(np.mean(vel_ax[m_out] - rv_at_out))
    bias_ret = float(np.mean(vel_ax[m_ret] - rv_at_ret))

    if use_radar:
        t_c, chi2_v, chi2_a, chi2_h, _ = parse_radar_dbg(log_path, in_bag=in_bag, odom_bag=bag_path, cov_scale=cov_scale)
    else:
        chi2_v = np.array([])
        chi2_a = np.array([])
        chi2_h = np.array([])
    n_chi = int(len(chi2_v))
    n_acc = int(np.sum(chi2_a == 1)) if n_chi > 0 else 0
    acc_pct = (n_acc / float(n_chi) * 100.0) if n_chi > 0 else None
    n_huber = int(np.sum(chi2_h == 1)) if n_chi > 0 else None
    med_nis = float(np.median(chi2_v)) if n_chi > 0 else None

    return {
        "dist_m": dist_m,
        "closure_3d_m": closure_m,
        "rel_drift_pct": drift_pct,
        "outbound_vel_bias_mps": bias_out,
        "return_vel_bias_mps": bias_ret,
        "chi2_total": n_chi,
        "chi2_accepted": n_acc,
        "chi2_pass_rate_pct": acc_pct,
        "huber_count": n_huber,
        "median_nis": med_nis,
    }


def run_exp05(runs_dir, lang="zh"):
    dst = os.path.join(OUT_ROOT, "exp05_ablation")
    os.makedirs(os.path.join(dst, "figures"), exist_ok=True)
    os.makedirs(os.path.join(dst, "data"), exist_ok=True)

    # Reuse axis_u and clean REVE axial velocity from exp04 raw_data.npz
    z4 = np.load(os.path.join(OUT_ROOT, "exp04_tunnel_localization/data/raw_data.npz"))
    axis_u = z4["axis_u"]
    rv_t_use = z4["rv_t_use"]
    rv_ax = z4["rv_ax"]

    tunnel_bag = os.path.join(REPO_ROOT, "src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_20261201_213601.bag")
    # 6 tunnel ablation groups
    groups = []
    # 1. Pure LIO
    m_base = eval_tunnel_run(os.path.join(runs_dir, "exp04_tunnel_base"), rv_t_use, rv_ax, axis_u, in_bag=tunnel_bag, use_radar=False)
    m_base["label"] = "① 原版纯 FAST-LIO2"
    m_base["short"] = "纯 LIO"
    m_base["source"] = "fresh_replay"
    groups.append(m_base)

    # 2. Pre-ICP (documented ruled-out historical record in CODEX_HANDOFF.md)
    groups.append({
        "label": "② Pre-ICP 预更新（历史记录）",
        "short": "Pre-ICP",
        "source": "documented_CODEX_HANDOFF",
        "dist_m": None,
        "closure_3d_m": 44.70,
        "rel_drift_pct": 26.23,
        "outbound_vel_bias_mps": None,
        "return_vel_bias_mps": None,
        "chi2_total": None,
        "chi2_accepted": None,
        "chi2_pass_rate_pct": None,
        "huber_count": None,
        "median_nis": None,
    })

    # 3. covariance_scale = 0.5
    m_cov = eval_tunnel_run(os.path.join(runs_dir, "exp05_tunnel_cov05"), rv_t_use, rv_ax, axis_u, in_bag=tunnel_bag, cov_scale=0.5)
    m_cov["label"] = "③ 协方差误缩 (cov_scale=0.5)"
    m_cov["short"] = "cov=0.5"
    m_cov["source"] = "fresh_replay"
    groups.append(m_cov)

    # 4. degen_ratio_hi = 0.35
    m_deg = eval_tunnel_run(os.path.join(runs_dir, "exp05_tunnel_degen035"), rv_t_use, rv_ax, axis_u, in_bag=tunnel_bag)
    m_deg["label"] = "④ 特征值硬投影 (degen_hi=0.35)"
    m_deg["short"] = "硬投影"
    m_deg["source"] = "fresh_replay"
    groups.append(m_deg)

    # 5. Sequential update (joint_update_en = false)
    m_seq = eval_tunnel_run(os.path.join(runs_dir, "exp05_tunnel_seq"), rv_t_use, rv_ax, axis_u, in_bag=tunnel_bag)
    m_seq["label"] = "⑤ 序贯更新 (joint=false)"
    m_seq["short"] = "序贯更新"
    m_seq["source"] = "fresh_replay"
    groups.append(m_seq)

    # 6. Full Joint IESKF (default)
    m_jnt = eval_tunnel_run(os.path.join(runs_dir, "exp04_tunnel_joint"), rv_t_use, rv_ax, axis_u, in_bag=tunnel_bag)
    m_jnt["label"] = "⑥ 本文完整联合 IESKF"
    m_jnt["short"] = "联合 IESKF"
    m_jnt["source"] = "fresh_replay"
    groups.append(m_jnt)

    # Delay compensation ablation on 165214 (high-dynamic) & 200534 (indoor air)
    delay_results = {}
    delay_arrays = {}
    bag_map = {
        "165214": os.path.join(REPO_ROOT, "src/FAST_LIO_GLOBAL/rosbags/mid360_reve_indoor_20261201_165214.bag"),
        "200534": os.path.join(REPO_ROOT, "src/FAST_LIO_GLOBAL/rosbags/mid360_reve_25deg_indoor_calib_air_20261130_200534.bag"),
    }
    for tag, cn in [("165214", "165214 室内高动态"), ("200534", "200534 室内空中")]:
        t_on, c_on, a_on, h_on, _ = parse_radar_dbg(
            os.path.join(runs_dir, f"exp03_{tag}_joint/laserMapping.log"),
            in_bag=bag_map[tag],
            odom_bag=os.path.join(runs_dir, f"exp03_{tag}_joint/output.bag"),
            delay_comp_en=True,
        )
        t_off, c_off, a_off, h_off, _ = parse_radar_dbg(
            os.path.join(runs_dir, f"exp05_{tag}_nodelay/laserMapping.log"),
            in_bag=bag_map[tag],
            odom_bag=os.path.join(runs_dir, f"exp05_{tag}_nodelay/output.bag"),
            delay_comp_en=False,
        )
        t0 = min(t_on[0], t_off[0]) if (len(t_on) and len(t_off)) else 0.0
        delay_arrays[tag] = {
            "t_on": t_on - t0, "c_on": c_on, "a_on": a_on,
            "t_off": t_off - t0, "c_off": c_off, "a_off": a_off,
        }
        delay_results[tag] = {
            "label": cn,
            "delay_off": {
                "total": int(len(c_off)),
                "accepted": int(np.sum(a_off == 1)),
                "pass_rate_pct": float(np.mean(a_off == 1) * 100.0) if len(c_off) else None,
                "median_nis": float(np.median(c_off)) if len(c_off) else None,
                "p95_nis": float(np.percentile(c_off, 95)) if len(c_off) else None,
            },
            "delay_on": {
                "total": int(len(c_on)),
                "accepted": int(np.sum(a_on == 1)),
                "pass_rate_pct": float(np.mean(a_on == 1) * 100.0) if len(c_on) else None,
                "median_nis": float(np.median(c_on)) if len(c_on) else None,
                "p95_nis": float(np.percentile(c_on, 95)) if len(c_on) else None,
            },
        }

    # Save lossless NPZ & CSVs
    np.savez_compressed(
        os.path.join(dst, "data/raw_data.npz"),
        t_165214_on=delay_arrays["165214"]["t_on"], chi2_165214_on=delay_arrays["165214"]["c_on"],
        t_165214_off=delay_arrays["165214"]["t_off"], chi2_165214_off=delay_arrays["165214"]["c_off"],
        t_200534_on=delay_arrays["200534"]["t_on"], chi2_200534_on=delay_arrays["200534"]["c_on"],
        t_200534_off=delay_arrays["200534"]["t_off"], chi2_200534_off=delay_arrays["200534"]["c_off"],
    )
    with open(os.path.join(dst, "data/ablation_summary.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["label", "closure_3d_m", "rel_drift_pct", "outbound_vel_bias_mps",
                    "return_vel_bias_mps", "chi2_pass_rate_pct", "huber_count", "median_nis"])
        for g in groups:
            w.writerow([g["label"], g["closure_3d_m"], g["rel_drift_pct"], g["outbound_vel_bias_mps"],
                        g["return_vel_bias_mps"], g["chi2_pass_rate_pct"], g["huber_count"], g["median_nis"]])

    metrics = {
        "experiment": "exp05_ablation",
        "tunnel_ablation": groups,
        "delay_comp_ablation": delay_results,
    }
    with open(os.path.join(dst, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump(metrics, f, indent=2, ensure_ascii=False)

    # --- Plot 1: 01_ablation_loop_error ---
    apply_thesis_style(lang=lang)
    fig, axes = plt.subplots(1, 2, figsize=(FIG_FULL_W, 70.0 * MM_TO_IN), facecolor="white")

    # Left: bar chart of 3D closure error across all 6 schemes
    ax1 = axes[0]
    format_axes(ax1)
    labels = [g["short"] for g in groups]
    vals = [g["closure_3d_m"] for g in groups]
    colors = ["#1B3B6F", "#7A8CA5", "#7A8CA5", "#7A8CA5", "#4B7299", "#D94E28"]
    xs = np.arange(len(labels))
    bars = ax1.bar(xs, vals, width=0.58, color=colors, edgecolor="#1A1A1A", linewidth=0.6)
    for bar, v in zip(bars, vals):
        ax1.text(bar.get_x() + bar.get_width() / 2.0, v + max(vals) * 0.02, f"{v:.2f}",
                 ha="center", va="bottom", fontsize=7.0)
    zh_tick_fp = FontProperties(fname=os.path.expanduser("~/.local/share/fonts/NotoSerifCJKsc-Regular.otf"), size=7.2)
    ax1.set_xticks(xs)
    ax1.set_xticklabels(labels, rotation=22, ha="right", fontproperties=zh_tick_fp)
    ax1.set_ylabel("起终点 3D 闭环误差 (m)")
    ax1.set_ylim(0, max(vals) * 1.16)
    ax1.set_title("(a) 各消融方案闭环误差对比", loc="left", pad=3.5)

    # Right: outbound & return axial velocity bias for replay groups (exclude Pre-ICP which has no per-frame log)
    ax2 = axes[1]
    format_axes(ax2)
    valid_g = [g for g in groups if g["outbound_vel_bias_mps"] is not None]
    x2 = np.arange(len(valid_g))
    w_bar = 0.34
    out_v = [abs(g["outbound_vel_bias_mps"]) for g in valid_g]
    ret_v = [abs(g["return_vel_bias_mps"]) for g in valid_g]
    ax2.bar(x2 - w_bar / 2, out_v, width=w_bar, color="#1B3B6F", edgecolor="#1A1A1A", linewidth=0.55, label="去程 (40–75 s)")
    ax2.bar(x2 + w_bar / 2, ret_v, width=w_bar, color="#D94E28", edgecolor="#1A1A1A", linewidth=0.55, label="返程 (85–125 s)")
    ax2.set_xticks(x2)
    ax2.set_xticklabels([g["short"] for g in valid_g], rotation=22, ha="right", fontproperties=zh_tick_fp)
    ax2.set_ylabel("平均轴向速度偏差绝对值 (m/s)")
    ax2.set_title("(b) 去/返程分段速度偏差对比", loc="left", pad=3.5)
    style_legend(ax2, loc="upper right")

    fig.tight_layout(w_pad=0.8)
    stem1 = os.path.join(dst, "figures/01_ablation_loop_error")
    for ext in ("png", "pdf", "svg"):
        kw = {"facecolor": "white", "edgecolor": "white", "bbox_inches": "tight", "pad_inches": 0.04}
        if ext == "png":
            kw["dpi"] = 600
        fig.savefig(f"{stem1}.{ext}", **kw)
    plt.close(fig)

    # --- Plot 2: 02_delay_comp_nis_cdf ---
    fig, axes = plt.subplots(1, 2, figsize=(FIG_FULL_W, 68.0 * MM_TO_IN), facecolor="white")
    da = delay_arrays["165214"]
    dr = delay_results["165214"]

    ax1 = axes[0]
    format_axes(ax1)
    ax1.plot(da["t_off"], da["c_off"], color="#1B3B6F", linewidth=0.85, alpha=0.85,
             label=f"关闭延迟补偿 ({dr['delay_off']['pass_rate_pct']:.1f}%)")
    ax1.plot(da["t_on"], da["c_on"], color="#D94E28", linestyle="--", linewidth=0.95, dashes=(4.0, 1.8),
             label=f"开启延迟补偿 ({dr['delay_on']['pass_rate_pct']:.1f}%)")
    ax1.axhline(16.0, **THESIS_STYLE["threshold"], label="门限 $\\chi^2=16$")
    ax1.set_yscale("log")
    ax1.set_ylim(0.05, 120.0)
    ax1.set_xlabel("时间 (s)")
    ax1.set_ylabel("NIS ($\\chi^2$)")
    ax1.set_title("(a) 165214 高动态 NIS 时序对比", loc="left", pad=3.5)
    style_legend(ax1, loc="upper right")

    ax2 = axes[1]
    format_axes(ax2)
    for arr, sty, lbl in [
        (da["c_off"], THESIS_STYLE["fastlio2"], f"165214 关闭 (中位={dr['delay_off']['median_nis']:.2f})"),
        (da["c_on"], THESIS_STYLE["proposed"], f"165214 开启 (中位={dr['delay_on']['median_nis']:.2f})"),
        (delay_arrays["200534"]["c_on"], {"color": "#2E7D5B", "linestyle": "-.", "linewidth": 0.95},
         f"200534 开启 (中位={delay_results['200534']['delay_on']['median_nis']:.2f})"),
    ]:
        s = np.sort(arr)
        y = np.arange(1, len(s) + 1) / float(len(s))
        ax2.plot(s, y, **sty, label=lbl)
    ax2.axvline(16.0, **THESIS_STYLE["threshold"], label="门限 $\\chi^2=16$")
    ax2.set_xlim(0.0, 25.0)
    ax2.set_ylim(0.0, 1.02)
    ax2.set_xlabel("NIS ($\\chi^2$)")
    ax2.set_ylabel("累积分布函数 CDF")
    ax2.set_title("(b) IMU 延迟补偿 NIS CDF 对比", loc="left", pad=3.5)
    style_legend(ax2, loc="lower right")

    fig.tight_layout(w_pad=0.8)
    save_thesis_figure(fig, os.path.join(dst, "figures/02_delay_comp_nis_cdf"))
    plt.close(fig)

    # SUMMARY.md
    lines = [
        "# 实验 5：关键模块消融与分段误差分析（对应论文 6.2.3）",
        "",
        "## 一、隧道 `213601` 六组控制变量消融表",
        "",
        "| 消融方案 | 3D 闭环误差 (m) | 相对漂移率 | 去程速度偏 (m/s) | 返程速度偏 (m/s) | 卡方通过率 | Huber 降权帧 | 中位 NIS |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for g in groups:
        def fmt(v, fstr):
            return fstr.format(v) if v is not None else "—"
        lines.append(
            f"| {g['label']} | {fmt(g['closure_3d_m'], '{:.2f}')} | {fmt(g['rel_drift_pct'], '{:.2f}%')} "
            f"| {fmt(g['outbound_vel_bias_mps'], '{:+.3f}')} | {fmt(g['return_vel_bias_mps'], '{:+.3f}')} "
            f"| {fmt(g['chi2_pass_rate_pct'], '{:.2f}%')} | {fmt(g['huber_count'], '{}')} | {fmt(g['median_nis'], '{:.2f}')} |"
        )
    lines.extend([
        "",
        "## 二、IMU 延迟补偿消融表（`165214` 高动态 & `200534` 室内空中）",
        "",
        "| 数据集 | `delay_comp_en=false` 通过率 / 中位 NIS / P95 NIS | `delay_comp_en=true` 通过率 / 中位 NIS / P95 NIS |",
        "| :--- | :---: | :---: |",
    ])
    for tag in ("165214", "200534"):
        r = delay_results[tag]
        o0, o1 = r["delay_off"], r["delay_on"]
        lines.append(
            f"| {r['label']} | {o0['pass_rate_pct']:.2f}% / {o0['median_nis']:.2f} / {o0['p95_nis']:.2f} "
            f"| **{o1['pass_rate_pct']:.2f}% / {o1['median_nis']:.2f} / {o1['p95_nis']:.2f}** |"
        )
    with open(os.path.join(dst, "SUMMARY.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("[Exp 05] Done ->", dst)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs-dir", required=True)
    ap.add_argument("--lang", choices=["zh", "en"], default="zh")
    args = ap.parse_args()
    run_exp05(args.runs_dir, lang=args.lang)
