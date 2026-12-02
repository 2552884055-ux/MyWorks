#!/usr/bin/env python3
"""Losslessly extract raw experimental arrays and quantitative metrics from ROS bags.

Never smooths, filters, or removes genuine experimental data. Saves raw_data.npz and
metrics_summary.json so figures can be regenerated cleanly in Chinese or English mode.
"""

import argparse
import json
import math
import os
import re

import numpy as np
import rosbag
import yaml


def quat_to_rot(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ], dtype=float)


def euler_sxyz_matrix(rx, ry, rz):
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def rot_to_euler_sxyz_deg(R):
    sy = max(-1.0, min(1.0, -R[2, 0]))
    pitch = math.asin(sy)
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        yaw = 0.0
    return np.degrees([roll, pitch, yaw])


def load_odom_bag(path):
    ts, pos, quat, vel, cov_diag = [], [], [], [], []
    with rosbag.Bag(path, "r") as bag:
        for _, msg, _ in bag.read_messages(topics=["/Odometry"]):
            t = msg.header.stamp.to_sec()
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            v = msg.twist.twist.linear
            c = msg.pose.covariance
            ts.append(t)
            pos.append([p.x, p.y, p.z])
            quat.append([q.x, q.y, q.z, q.w])
            vel.append([v.x, v.y, v.z])
            cov_diag.append([c[0], c[7], c[14], c[21], c[28], c[35]])
    return (
        np.array(ts, dtype=float),
        np.array(pos, dtype=float),
        np.array(quat, dtype=float),
        np.array(vel, dtype=float),
        np.array(cov_diag, dtype=float),
    )


def inspect_input_bag(path):
    size_mb = os.path.getsize(path) / (1024.0 * 1024.0)
    lidar_ts, lidar_pts = [], []
    imu_ts, imu_acc, imu_gyr = [], [], []
    imu_nan = 0
    reve_ts, reve_vel = [], []
    reve_frames = set()
    reve_pd_ok = 0
    radar_pcl_count = 0
    orig_odom_count = 0

    with rosbag.Bag(path, "r") as bag:
        t_start = bag.get_start_time()
        t_end = bag.get_end_time()
        for topic, msg, _ in bag.read_messages():
            if topic == "/livox/lidar":
                lidar_ts.append(msg.header.stamp.to_sec())
                lidar_pts.append(msg.point_num)
            elif topic == "/livox/imu":
                imu_ts.append(msg.header.stamp.to_sec())
                a = [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]
                g = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
                if not np.isfinite(a + g).all():
                    imu_nan += 1
                imu_acc.append(a)
                imu_gyr.append(g)
            elif topic == "/reve/velocity":
                reve_ts.append(msg.header.stamp.to_sec())
                reve_frames.add(msg.header.frame_id)
                v = [msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z]
                C = np.array(msg.twist.covariance, dtype=float).reshape(6, 6)[:3, :3]
                eigvals = np.linalg.eigvalsh(0.5 * (C + C.T))
                if np.all(np.isfinite(C)) and np.all(eigvals > 0):
                    reve_pd_ok += 1
                reve_vel.append(v)
            elif topic == "/ti_mmwave/radar_scan_pcl":
                radar_pcl_count += 1
            elif topic == "/Odometry":
                orig_odom_count += 1

    lidar_ts = np.array(lidar_ts)
    imu_ts = np.array(imu_ts)
    imu_acc = np.array(imu_acc)
    imu_gyr = np.array(imu_gyr)
    reve_ts = np.array(reve_ts)
    reve_vel = np.array(reve_vel)

    reve_speed = np.linalg.norm(reve_vel, axis=1)
    reve_zero = int(np.sum(reve_speed < 1e-6))
    reve_active = int(len(reve_speed) - reve_zero)

    m_stat = (imu_ts - imu_ts[0]) < 5.0
    acc_mean = imu_acc[m_stat].mean(axis=0)
    acc_norm = acc_mean / np.linalg.norm(acc_mean)
    imu_pitch_deg = math.degrees(math.atan2(acc_norm[0], acc_norm[2]))
    imu_roll_deg = math.degrees(math.atan2(-acc_norm[1], math.hypot(acc_norm[0], acc_norm[2])))

    info = {
        "bag_path": os.path.abspath(path),
        "size_mb": size_mb,
        "duration_s": t_end - t_start,
        "lidar_count": len(lidar_ts),
        "lidar_ooo": int(np.sum(np.diff(lidar_ts) <= 0)),
        "lidar_min_pts": int(np.min(lidar_pts)),
        "lidar_avg_dt": float(np.mean(np.diff(lidar_ts))),
        "imu_count": len(imu_ts),
        "imu_ooo": int(np.sum(np.diff(imu_ts) <= 0)),
        "imu_nan": imu_nan,
        "imu_hz": float(1.0 / np.mean(np.diff(imu_ts))),
        "imu_static_pitch_deg": imu_pitch_deg,
        "imu_static_roll_deg": imu_roll_deg,
        "imu_g0_unit": acc_norm.tolist(),
        "reve_count": len(reve_ts),
        "reve_frames": sorted(list(reve_frames)),
        "reve_pd_ok": reve_pd_ok,
        "reve_zero": reve_zero,
        "reve_active": reve_active,
        "radar_pcl_count": radar_pcl_count,
        "orig_odom_count": orig_odom_count,
    }
    return info, imu_ts, imu_gyr, reve_ts, reve_vel


def parse_chi2_log(log_path):
    pat = re.compile(
        r"\[DEBUG\] \[(?:[0-9]+\.[0-9]+,\s*)?([0-9]+\.[0-9]+)\]: REVE velocity (accepted|rejected): chi2=([0-9.eE+-]+)"
    )
    ts, accepted, chi2s, huber, spd_gate = [], [], [], [], []
    with open(log_path, "r", errors="ignore") as f:
        for line in f:
            m = pat.search(line)
            if m:
                ts.append(float(m.group(1)))
                accepted.append(m.group(2) == "accepted")
                chi2s.append(float(m.group(3)))
                huber.append("huber_recovery" in line)
                spd_gate.append("spd=" in line)
    return (
        np.array(ts),
        np.array(accepted, dtype=bool),
        np.array(chi2s),
        np.array(huber, dtype=bool),
        np.array(spd_gate, dtype=bool),
    )


def interp_vec(t_src, y_src, t_dst):
    out = np.zeros((len(t_dst), y_src.shape[1]), dtype=float)
    for k in range(y_src.shape[1]):
        out[:, k] = np.interp(t_dst, t_src, y_src[:, k])
    return out


def extract_all(in_bag, base_bag, fused_bag, fused_log, cfg_path, out_data_dir):
    with open(cfg_path, "r") as f:
        cfg = yaml.safe_load(f)

    R_IR = np.array(cfg["radar"]["extrinsic_R"], dtype=float).reshape(3, 3)
    T_IR = np.array(cfg["radar"]["extrinsic_T"], dtype=float)
    time_offset = float(cfg["radar"]["time_offset"])
    chi2_thr = float(cfg["radar"]["chi2_thr"])
    imu_pos_body = np.array(cfg["body_kinematics"]["imu_position"], dtype=float)
    imu_rpy_rad = np.radians(cfg["body_kinematics"]["imu_rpy_deg"])
    R_IB = euler_sxyz_matrix(*imu_rpy_rad).T
    center_in_imu = -R_IB @ imu_pos_body

    bag_info, imu_ts, imu_gyr, reve_ts, reve_vel = inspect_input_bag(in_bag)
    t_b, p_b, q_b, v_b, c_b = load_odom_bag(base_bag)
    t_f, p_f, q_f, v_f, c_f = load_odom_bag(fused_bag)

    idx_b, idx_f = [], []
    j = 0
    for i in range(len(t_b)):
        while j + 1 < len(t_f) and abs(t_f[j + 1] - t_b[i]) < abs(t_f[j] - t_b[i]):
            j += 1
        if abs(t_f[j] - t_b[i]) < 1e-3:
            idx_b.append(i)
            idx_f.append(j)
    idx_b = np.array(idx_b)
    idx_f = np.array(idx_f)

    t = t_b[idx_b]
    t0 = t[0]
    t_rel = t - t0
    p_b, q_b, v_b, c_b = p_b[idx_b], q_b[idx_b], v_b[idx_b], c_b[idx_b]
    p_f, q_f, v_f, c_f = p_f[idx_f], q_f[idx_f], v_f[idx_f], c_f[idx_f]
    N = len(t)

    # ROS PoseWithCovariance: 0,7,14 -> position variance [m^2]; 21,28,35 -> orientation variance [rad^2]
    pos_std_b_mm = 1000.0 * np.sqrt(np.maximum(c_b[:, :3], 0.0))
    pos_std_f_mm = 1000.0 * np.sqrt(np.maximum(c_f[:, :3], 0.0))
    rot_std_b_deg = np.degrees(np.sqrt(np.maximum(c_b[:, 3:], 0.0)))
    rot_std_f_deg = np.degrees(np.sqrt(np.maximum(c_f[:, 3:], 0.0)))

    dp_mm = (p_f - p_b) * 1000.0
    dp_norm_mm = np.linalg.norm(dp_mm, axis=1)

    m_imu_stat = (imu_ts - imu_ts[0]) < 5.0
    gyr_bias = imu_gyr[m_imu_stat].mean(axis=0)
    gyr_at_odom = interp_vec(imu_ts, imu_gyr - gyr_bias, t)

    v_I_b = np.zeros((N, 3))
    v_I_f = np.zeros((N, 3))
    v_B_b = np.zeros((N, 3))
    v_B_f = np.zeros((N, 3))
    d_euler_deg = np.zeros((N, 3))

    for i in range(N):
        Rb = quat_to_rot(q_b[i])
        Rf = quat_to_rot(q_f[i])
        v_I_b[i] = Rb.T @ v_b[i]
        v_I_f[i] = Rf.T @ v_f[i]
        om = gyr_at_odom[i]
        v_B_b[i] = R_IB.T @ (v_I_b[i] + np.cross(om, center_in_imu))
        v_B_f[i] = R_IB.T @ (v_I_f[i] + np.cross(om, center_in_imu))
        d_euler_deg[i] = rot_to_euler_sxyz_deg(Rb.T @ Rf)

    dv_3d_mmps = np.linalg.norm(v_I_f - v_I_b, axis=1) * 1000.0

    t_reve_cal = reve_ts + time_offset
    t_reve_rel = t_reve_cal - t0
    reve_spd = np.linalg.norm(reve_vel, axis=1)
    m_reve_valid = (reve_spd >= 1e-6) & (t_reve_cal >= t[0]) & (t_reve_cal <= t[-1])
    t_rv = t_reve_cal[m_reve_valid]
    t_rv_rel = t_reve_rel[m_reve_valid]
    gyr_at_rv = interp_vec(imu_ts, imu_gyr - gyr_bias, t_rv)
    v_I_reve = (R_IR @ reve_vel[m_reve_valid].T).T - np.cross(gyr_at_rv, T_IR)
    v_B_reve = (R_IB.T @ (v_I_reve + np.cross(gyr_at_rv, center_in_imu)).T).T

    v_I_b_at_rv = interp_vec(t, v_I_b, t_rv)
    v_I_f_at_rv = interp_vec(t, v_I_f, t_rv)
    err_b_rv = (v_I_b_at_rv - v_I_reve) * 1000.0
    err_f_rv = (v_I_f_at_rv - v_I_reve) * 1000.0

    chi2_t, chi2_acc, chi2_val, chi2_huber, chi2_spd_gate = parse_chi2_log(fused_log)
    chi2_t_rel = chi2_t - t0

    spd_b = np.linalg.norm(v_b, axis=1)
    motion_idx = np.where(spd_b > 0.1)[0]
    t_motion_start = float(t_rel[motion_idx[0]]) if len(motion_idx) > 0 else 10.0
    m_motion = (t_rel >= t_motion_start) & (np.all(c_b > 0, axis=1)) & (np.all(c_f > 0, axis=1))

    dt_arr = np.diff(t)
    smooth_b = float(np.sqrt(np.mean((np.linalg.norm(np.diff(v_b, axis=0), axis=1) / dt_arr) ** 2)))
    smooth_f = float(np.sqrt(np.mean((np.linalg.norm(np.diff(v_f, axis=0), axis=1) / dt_arr) ** 2)))

    n_chi2 = len(chi2_val)
    n_acc = int(np.sum(chi2_acc))
    n_rej = int(np.sum(~chi2_acc))
    acc_vals = chi2_val[chi2_acc]

    metrics = {
        "bag_info": bag_info,
        "time_offset_s": time_offset,
        "chi2_thr": chi2_thr,
        "matched_frames": N,
        "odom_duration_s": float(t_rel[-1]),
        "dist_b_m": float(np.sum(np.linalg.norm(np.diff(p_b, axis=0), axis=1))),
        "dist_f_m": float(np.sum(np.linalg.norm(np.diff(p_f, axis=0), axis=1))),
        "dp_axis_rmse_mm": np.sqrt(np.mean(dp_mm ** 2, axis=0)).tolist(),
        "dp_3d_rmse_mm": float(np.sqrt(np.mean(dp_norm_mm ** 2))),
        "dp_3d_max_mm": float(np.max(dp_norm_mm)),
        "euler_rmse_deg": np.sqrt(np.mean(d_euler_deg ** 2, axis=0)).tolist(),
        "euler_max_deg": np.max(np.abs(d_euler_deg), axis=0).tolist(),
        "dv_3d_rmse_mmps": float(np.sqrt(np.mean(dv_3d_mmps ** 2))),
        "smooth_b_mps2": smooth_b,
        "smooth_f_mps2": smooth_f,
        "rv_3d_rmse_b_mmps": float(np.sqrt(np.mean(np.sum(err_b_rv ** 2, axis=1)))),
        "rv_3d_rmse_f_mmps": float(np.sqrt(np.mean(np.sum(err_f_rv ** 2, axis=1)))),
        "pos_1sig_b_mm": pos_std_b_mm[m_motion].mean(axis=0).tolist(),
        "pos_1sig_f_mm": pos_std_f_mm[m_motion].mean(axis=0).tolist(),
        "rot_1sig_b_deg": rot_std_b_deg[m_motion].mean(axis=0).tolist(),
        "rot_1sig_f_deg": rot_std_f_deg[m_motion].mean(axis=0).tolist(),
        "chi2": {
            "total": n_chi2,
            "accepted": n_acc,
            "rejected": n_rej,
            "huber_recovery": int(np.sum(chi2_huber)),
            "speed_gated": int(np.sum(chi2_spd_gate)),
            "accept_rate_pct": (100.0 * n_acc / n_chi2) if n_chi2 else 0.0,
            "acc_med": float(np.median(acc_vals)) if n_acc else 0.0,
            "acc_mean": float(np.mean(acc_vals)) if n_acc else 0.0,
            "acc_p90": float(np.percentile(acc_vals, 90)) if n_acc else 0.0,
            "acc_max": float(np.max(acc_vals)) if n_acc else 0.0,
        },
    }

    os.makedirs(out_data_dir, exist_ok=True)
    npz_path = os.path.join(out_data_dir, "raw_data.npz")
    json_path = os.path.join(out_data_dir, "metrics_summary.json")

    np.savez_compressed(
        npz_path,
        t_rel=t_rel,
        p_b=p_b,
        p_f=p_f,
        v_b=v_b,
        v_f=v_f,
        imu_g0_unit=np.array(bag_info["imu_g0_unit"], dtype=float),
        dp_mm=dp_mm,
        dp_norm_mm=dp_norm_mm,
        d_euler_deg=d_euler_deg,
        v_I_b=v_I_b,
        v_I_f=v_I_f,
        dv_3d_mmps=dv_3d_mmps,
        v_B_b=v_B_b,
        v_B_f=v_B_f,
        t_rv_rel=t_rv_rel,
        v_I_reve=v_I_reve,
        v_B_reve=v_B_reve,
        pos_std_b_mm=pos_std_b_mm,
        pos_std_f_mm=pos_std_f_mm,
        rot_std_b_deg=rot_std_b_deg,
        rot_std_f_deg=rot_std_f_deg,
        chi2_t_rel=chi2_t_rel,
        chi2_acc=chi2_acc,
        chi2_val=chi2_val,
        chi2_huber=chi2_huber,
        chi2_spd_gate=chi2_spd_gate,
    )
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(metrics, f, indent=2, ensure_ascii=False)

    print(f"Saved lossless raw data: {npz_path}")
    print(f"Saved metrics summary  : {json_path}")


def main():
    parser = argparse.ArgumentParser(description="Extract lossless raw experiment data from ROS bags.")
    parser.add_argument("--in-bag", required=True)
    parser.add_argument("--base-bag", required=True)
    parser.add_argument("--fused-bag", required=True)
    parser.add_argument("--fused-log", required=True)
    parser.add_argument("--config", required=True)
    parser.add_argument("--out-data-dir", required=True)
    args = parser.parse_args()
    extract_all(args.in_bag, args.base_bag, args.fused_bag, args.fused_log, args.config, args.out_data_dir)


if __name__ == "__main__":
    main()
