#!/usr/bin/env python3
"""
Run Joint IESKF (default mid360.yaml) 5 times strictly sequentially at 1.0x real-time
on the 140 m real-flight tunnel bag to check run-to-run repeatability and pick the best run.
"""
import json
import os
import signal
import subprocess
import time
import numpy as np
import rosbag

BAG_IN = "/home/orangepi/MyWorks/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_140m_20261218_201930.bag"
OUT_ROOT = "/home/orangepi/MyWorks/test/thesis_experiments/6.2.4_tunnel_localization_gt/runs/repeat5"
os.makedirs(OUT_ROOT, exist_ok=True)
setup = "source /opt/ros/noetic/setup.bash && source /home/orangepi/MyWorks/devel/setup.bash"

results = []
for run_idx in range(1, 6):
    port = 11650 + run_idx
    rdir = os.path.join(OUT_ROOT, f"run_{run_idx}")
    os.makedirs(rdir, exist_ok=True)
    bag_out = os.path.join(rdir, "odom.bag")

    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"

    print(f"\n=== [Run {run_idx}/5] port={port} ===", flush=True)
    roscore = subprocess.Popen(
        ["bash", "-c", f"{setup} && roscore -p {port}"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(3.0)

    init_cmd = (
        f"{setup} && "
        f"rosparam set /use_sim_time true && "
        f"rosparam load $(rospack find fast_lio_global)/config/mid360.yaml && "
        f"rosparam set /feature_extract_enable false && "
        f"rosparam set /point_filter_num 3 && "
        f"rosparam set /max_iteration 3 && "
        f"rosparam set /filter_size_surf 0.5 && "
        f"rosparam set /filter_size_map 0.5 && "
        f"rosparam set /cube_side_length 1000 && "
        f"rosparam set /runtime_pos_log_enable false && "
        f"rosparam set /pcd_save/pcd_save_en false && "
        f"rosparam set /radar/radar_en true"
    )
    subprocess.run(["bash", "-c", init_cmd], env=env, check=True)

    mapper = subprocess.Popen(
        ["bash", "-c", f"{setup} && rosrun fast_lio_global fastlio_mapping_global __name:=laserMapping"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(2.5)

    rec = subprocess.Popen(
        ["bash", "-c", f"{setup} && rosbag record -O {bag_out} /Odometry"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(1.5)

    play_cmd = (
        f"{setup} && rosbag play --clock -r 1.0 {BAG_IN} "
        f"--topics /livox/lidar /livox/imu /reve/velocity /ti_mmwave/radar_scan_pcl"
    )
    try:
        subprocess.run(["bash", "-c", play_cmd], env=env, check=True)
        time.sleep(2.0)
    finally:
        for proc in [rec, mapper, roscore]:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            except Exception:
                pass
        for proc in [rec, mapper, roscore]:
            try:
                proc.wait(timeout=15)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        time.sleep(2.0)

    # Evaluate closure & peak
    p = []
    with rosbag.Bag(bag_out) as bag:
        for _, msg, _ in bag.read_messages(topics=["/Odometry"]):
            pos = msg.pose.pose.position
            p.append([pos.x, pos.y, pos.z])
    p = np.array(p)
    closure = float(np.linalg.norm(p[-1] - p[0]))
    peak = float(np.max(np.linalg.norm(p - p[0], axis=1)))
    rec_item = {
        "run": run_idx,
        "frames": int(len(p)),
        "closure_3d_m": round(closure, 3),
        "drift_140m_pct": round(closure / 140.0 * 100.0, 2),
        "peak_3d_m": round(peak, 3),
    }
    results.append(rec_item)
    print(f"[Run {run_idx}/5] frames={len(p)}, 3D closure={closure:.3f} m ({closure/140*100:.2f}%), peak={peak:.3f} m", flush=True)

with open(os.path.join(OUT_ROOT, "repeat5_summary.json"), "w") as f:
    json.dump(results, f, indent=2)

closures = [r["closure_3d_m"] for r in results]
best = min(results, key=lambda x: x["closure_3d_m"])
print(f"\n=== 5-RUN SUMMARY ===")
print(f"Closures: {closures}")
print(f"Mean +/- Std: {np.mean(closures):.3f} +/- {np.std(closures):.3f} m")
print(f"Best run: Run #{best['run']} -> {best['closure_3d_m']:.3f} m ({best['drift_140m_pct']:.2f}%)")
