#!/usr/bin/env python3
"""Export per-frame LiDAR translation geometry and thesis figures."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from thesis_plot_style import FIG_FULL_W, THESIS_STYLE, apply_thesis_style, format_axes
import matplotlib.pyplot as plt
from matplotlib.backends.backend_cairo import FigureCanvasCairo


DATASETS = {
    "tunnel_joint": ("mid360_reve_tunnel_20261201_213601.bag", True),
    "indoor_ground": ("mid360_reve_indoor_20261201_165214.bag", True),
    "indoor_air": ("mid360_reve_25deg_indoor_calib_air_20261130_200534.bag", True),
    "tunnel_lidar": ("mid360_reve_tunnel_20261201_213601.bag", False),
}
WINDOWS = (
    ("tunnel_joint", "portal", 5, 15),
    ("tunnel_joint", "outbound", 40, 75),
    ("tunnel_joint", "return", 85, 125),
    ("indoor_ground", "all", 0, None),
    ("indoor_air", "all", 0, None),
    ("tunnel_lidar", "outbound", 40, 75),
    ("tunnel_lidar", "return", 85, 125),
)
FIELDS = ("stamp_s", "t_s", "matches", "h_xx", "h_xy", "h_xz", "h_yy", "h_yz", "h_zz",
          "p_x_m", "p_y_m", "p_z_m", "lambda_min", "lambda_mid", "lambda_max",
          "lambda_min_per_match", "lambda_mid_per_match", "lambda_max_per_match",
          "rho_min_mid", "rho_mid_max", "u_min_x", "u_min_y", "u_min_z", "axis_error_deg",
          "tunnel_axis_information_per_match")
COLUMN = {key: index for index, key in enumerate(FIELDS)}
LABELS = {
    "zh": dict(portal="隧道口", outbound="隧道去程", return_="隧道返程", ground="室内地面",
               air="室内手持抬起", lidar="纯激光", time="相对首帧激光的时间 (s)",
               eig="单位匹配的特征值", ratio="最弱与次弱特征值之比", angle="弱轴与隧道轴夹角 (°)",
               cdf="累积帧占比 (%)", axial="隧道轴向"),
    "en": dict(portal="Tunnel portal", outbound="Tunnel outbound", return_="Tunnel inbound",
               ground="Indoor ground", air="Indoor handheld", lidar="LiDAR only",
               time="Time from first LiDAR scan (s)", eig="Eigenvalue per match",
               ratio="Weakest-to-middle eigenvalue ratio", angle="Weak-axis deviation (°)",
               cdf="Cumulative frames (%)", axial="Tunnel axis"),
}


def eigenspectrum(raw, origin, axis=None):
    timestamps, matches = raw[:, 0], raw[:, 1]
    if not (np.isfinite(raw).all() and np.all(np.diff(timestamps) > 0) and np.all(matches >= 0)):
        raise ValueError("Probe input must contain finite, strictly ordered measurements")
    time = timestamps - origin
    upper = np.triu_indices(3)
    hessian = np.zeros((len(raw), 3, 3))
    hessian[:, upper[0], upper[1]] = raw[:, 2:8]
    hessian[:, upper[1], upper[0]] = raw[:, 2:8]
    eigenvalues = np.full((len(raw), 3), np.nan)
    directions = eigenvalues.copy()
    valid = matches >= 20
    values, vectors = np.linalg.eigh(hessian[valid])
    if np.any(values[:, 0] < -1e-8):
        raise ValueError("Expected a positive semidefinite translation information matrix")
    if not np.allclose(hessian.trace(axis1=1, axis2=2)[valid], matches[valid], rtol=1e-4):
        raise ValueError("The trace must match the number of unit normals")
    eigenvalues[valid] = np.maximum(values, 0)
    directions[valid] = vectors[:, :, 0]
    ratios = np.full((len(raw), 2), np.nan)
    np.divide(eigenvalues[:, :2], eigenvalues[:, 1:], out=ratios,
              where=eigenvalues[:, 1:] > 1e-6)
    angle = np.full(len(raw), np.nan)
    axial = np.full(len(raw), np.nan)
    if axis is not None:
        if axis is True:
            positions = raw[(time >= 40) & (time < 75), 8:11]
            _, _, basis = np.linalg.svd(positions - positions.mean(axis=0), full_matrices=False)
            axis = basis[0]
            if axis @ (positions[-1] - positions[0]) < 0:
                axis = -axis
        # The sign of an eigenvector is arbitrary.
        angle[valid] = np.rad2deg(np.arccos(np.clip(np.abs(directions[valid] @ axis), 0, 1)))
        axial[valid] = (hessian[valid] @ axis) @ axis / matches[valid]
        assert np.all(eigenvalues[valid, 0] / matches[valid] <= axial[valid] + 1e-10)
        assert np.all(eigenvalues[valid, 2] / matches[valid] >= axial[valid] - 1e-10)
    per_match = eigenvalues / np.maximum(matches[:, None], 1)
    return np.column_stack((timestamps, time, raw[:, 1:], eigenvalues, per_match,
                            ratios, directions, angle, axial)), axis


def window_rows(data, start, stop):
    time = data[:, COLUMN["t_s"]]
    select = (time >= start) & np.isfinite(data[:, COLUMN["rho_min_mid"]])
    if stop is not None:
        select &= time < stop
    return data[select]


def summarise(data):
    result = []
    for name, segment, start, stop in WINDOWS:
        rows = window_rows(data[name], start, stop)
        ratio = rows[:, COLUMN["rho_min_mid"]]
        angle = rows[:, COLUMN["axis_error_deg"]]
        q1, med, q3 = np.percentile(ratio, [25, 50, 75])
        result.append(dict(
            dataset=name, segment=segment, start_s=start, stop_s=stop, n=len(rows),
            matches_median=float(np.median(rows[:, COLUMN["matches"]])),
            rho_q25=float(q1), rho_median=float(med), rho_q75=float(q3),
            rho_p10=float(np.percentile(ratio, 10)), rho_p90=float(np.percentile(ratio, 90)),
            pct_rho_lt_035=float(100 * np.mean(ratio < .35)),
            pct_rho_le_015=float(100 * np.mean(ratio <= .15)),
            lambda_min_per_match_median=float(np.median(rows[:, COLUMN["lambda_min_per_match"]])),
            rho_mid_max_median=float(np.median(rows[:, COLUMN["rho_mid_max"]])),
            axis_error_deg_median=float(np.median(angle)) if np.isfinite(angle).all() else None,
            axis_error_deg_p90=float(np.percentile(angle, 90)) if np.isfinite(angle).all() else None,
            axial_information_median=float(np.median(rows[:, COLUMN["tunnel_axis_information_per_match"]]))
            if np.isfinite(angle).all() else None,
        ))
    return result


def save_figure(fig, directory, stem):
    directory.mkdir(parents=True, exist_ok=True)
    with plt.rc_context({"savefig.bbox": None}):
        fig.savefig(directory / f"{stem}.png", dpi=600)
        fig.savefig(directory / f"{stem}.svg")
    # Select the Cairo PDF renderer explicitly on Matplotlib 3.1.
    original_canvas = fig.canvas
    cairo_canvas = FigureCanvasCairo(fig)
    with (directory / f"{stem}.pdf").open("wb") as stream:
        cairo_canvas.print_pdf(stream)
    fig.set_canvas(original_canvas)


def plot_tunnel(data, directory, text):
    joint = data["tunnel_joint"]
    pure = data["tunnel_lidar"]
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(FIG_FULL_W, 4.8))
    for ax in axes:
        for left, right in ((40, 75), (85, 125)):
            ax.axvspan(left, right, color="#EDF1F6", zorder=0)
    for order, name in enumerate(("min", "mid", "max")):
        axes[0].plot(joint[:, COLUMN["t_s"]], joint[:, COLUMN[f"lambda_{name}_per_match"]],
                     label=rf"$\lambda_{{\mathrm{{{name}}}}}/N$",
                     **THESIS_STYLE[f"axis_{'xyz'[order]}"])
    axes[0].plot(joint[:, COLUMN["t_s"]], joint[:, COLUMN["tunnel_axis_information_per_match"]],
                 label=text["axial"],
                 color="#1A1A1A", linestyle="--", linewidth=.9)
    axes[0].set_ylabel(text["eig"])
    axes[0].legend(loc="upper right", ncol=4)
    axes[1].plot(pure[:, COLUMN["t_s"]], pure[:, COLUMN["rho_min_mid"]],
                 label="FAST-LIO2", **THESIS_STYLE["fastlio2"])
    axes[1].plot(joint[:, COLUMN["t_s"]], joint[:, COLUMN["rho_min_mid"]],
                 label="FAST-LIO2 + REVE", **THESIS_STYLE["proposed"])
    for threshold in (.15, .35):
        axes[1].axhline(threshold, **THESIS_STYLE["threshold"], alpha=.58)
    axes[1].set_ylabel(text["ratio"])
    axes[1].legend(loc="upper right", ncol=2)
    axes[2].plot(joint[:, COLUMN["t_s"]], joint[:, COLUMN["axis_error_deg"]], **THESIS_STYLE["proposed"])
    axes[2].set_ylabel(text["angle"])
    axes[2].set(xlim=(0, np.ceil(joint[-1, 1] / 5) * 5), ylim=(0, 90), xlabel=text["time"])
    for ax in axes:
        format_axes(ax)
    fig.tight_layout(h_pad=0.4)
    save_figure(fig, directory, "01_tunnel_translation_geometry")
    plt.close(fig)


def plot_distribution(data, directory, text):
    fig, ax = plt.subplots(figsize=(FIG_FULL_W, 2.8))
    labels = [text[key] for key in ("portal", "outbound", "return_", "ground", "air")]
    colors = ("#1A1A1A", "#D94E28", "#A93D69", "#1B3B6F", "#2E7D5B")
    linestyles = ("-", "--", "-.", "-", ":")
    for (name, _, start, stop), label, color, linestyle in zip(WINDOWS[:5], labels, colors, linestyles):
        values = np.sort(window_rows(data[name], start, stop)[:, COLUMN["rho_min_mid"]])
        x = np.r_[0, values, 1]
        y = np.r_[0, np.arange(1, len(values) + 1) * (100.0 / len(values)), 100]
        ax.step(x, y, where="post", label=label, color=color, linestyle=linestyle, linewidth=1.1)
    for threshold in (.15, .35):
        ax.axvline(threshold, **THESIS_STYLE["threshold"], alpha=.58)
    ax.set(xlim=(0, 1), ylim=(0, 101),
           xlabel=rf"$\rho=\lambda_{{\min}}/\lambda_{{\mathrm{{mid}}}}$", ylabel=text["cdf"])
    ax.legend(loc="lower right", ncol=2)
    format_axes(ax)
    fig.tight_layout()
    save_figure(fig, directory, "02_scene_degeneracy_distribution")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw-dir", type=Path, required=True)
    parser.add_argument("--bag-dir", type=Path, required=True)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--lang", choices=tuple(LABELS), default="zh")
    args = parser.parse_args()
    import rosbag

    apply_thesis_style(args.lang, verbose=True)
    raw_output = args.out_dir / "data"
    raw_output.mkdir(parents=True, exist_ok=True)
    data = {}
    metadata = {}
    raw_arrays = {}
    axis = None
    for name, (filename, radar_enabled) in DATASETS.items():
        with rosbag.Bag(str(args.bag_dir / filename)) as bag:
            _, msg, _ = next(bag.read_messages(topics=["/livox/lidar"]))
            origin = msg.header.stamp.to_sec()
            lidar_count = bag.get_message_count("/livox/lidar")
        raw = np.loadtxt(args.raw_dir / f"{name}.csv", delimiter=",")
        reference = True if name == "tunnel_joint" else axis if name == "tunnel_lidar" else None
        matrix, result_axis = eigenspectrum(raw, origin, axis=reference)
        if name == "tunnel_joint":
            axis = result_axis
        data[name] = matrix
        raw_arrays[f"{name}_probe"] = raw
        raw_arrays[name] = matrix
        metadata[name] = dict(bag=filename, radar_enabled=radar_enabled,
                              time_origin_s=origin, input_lidar_frames=lidar_count,
                              output_frames=len(matrix),
                              valid_geometry_frames=int(np.isfinite(matrix[:, COLUMN["rho_min_mid"]]).sum()))
        np.savetxt(raw_output / f"{name}_per_frame.csv", matrix, header=",".join(FIELDS),
                   comments="", delimiter=",", fmt="%.17g")
    summary = summarise(data)
    np.savez_compressed(raw_output / "raw_data.npz", **raw_arrays, columns=FIELDS, tunnel_axis=axis)
    with (raw_output / "summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)
    (raw_output / "metrics.json").write_text(json.dumps(
        dict(datasets=metadata, tunnel_axis_world=axis.tolist(), rows=summary),
        indent=2, allow_nan=False) + "\n")
    plot_tunnel(data, args.out_dir / "figures", LABELS[args.lang])
    plot_distribution(data, args.out_dir / "figures", LABELS[args.lang])


if __name__ == "__main__":
    main()
