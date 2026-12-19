#!/usr/bin/env python3
"""
Verify 100% deterministic offline bag mode in fastlio_mapping_global:
Run 3 consecutive times on the 140 m real-flight tunnel bag using offline_bag_path,
compare final 3D closure, peak distance, and max frame-by-frame trajectory difference.
"""
import os
import signal
import subprocess
import time
import numpy as np
import rosbag

BAG_IN = "/home/orangepi/MyWorks/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_140m_20261218_201930.bag"
OUT_ROOT = "/home/orangepi/MyWorks/test/thesis_experiments/6.2.4_tunnel_localization_gt/runs/deterministic_verify"
os.makedirs(OUT_ROOT, exist_ok=True)
setup = "source /opt/ros/noetic/setup.bash && source /home/orangepi/MyWorks/devel/setup.bash"

trajs = []
for run_idx in range(1, 4):
    port = 11670 + run_idx
    bag_out = os.path.join(OUT_ROOT, f"det_run_{run_idx}.bag")
    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"
    env["OMP_NUM_THREADS"] = "1"

    roscore = subprocess.Popen(
        ["bash", "-c", f"{setup} && roscore -p {port}"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(2.5)

    init_cmd = (
        f"{setup} && "
        f"rosparam load $(rospack find fast_lio_global)/config/mid360.yaml && "
        f"rosparam set /feature_extract_enable false && "
        f"rosparam set /point_filter_num 3 && "
        f"rosparam set /max_iteration 3 && "
        f"rosparam set /filter_size_surf 0.5 && "
        f"rosparam set /filter_size_map 0.5 && "
        f"rosparam set /cube_side_length 1000 && "
        f"rosparam set /runtime_pos_log_enable false && "
        f"rosparam set /pcd_save/pcd_save_en false && "
        f"rosparam set /radar/radar_en true && "
        f"rosparam set /offline_bag_path {BAG_IN}"
    )
    subprocess.run(["bash", "-c", init_cmd], env=env, check=True)

    rec = subprocess.Popen(
        ["bash", "-c", f"{setup} && rosbag record -O {bag_out} /Odometry"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(1.5)

    t0 = time.time()
    try:
        subprocess.run(
            ["bash", "-c", f"{setup} && rosrun fast_lio_global fastlio_mapping_global __name:=laserMapping"],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True
        )
        time.sleep(1.5)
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
        time.sleep(1.0)

    dt = time.time() - t0
    p = []
    with rosbag.Bag(bag_out) as bag:
        for _, msg, _ in bag.read_messages(topics=["/Odometry"]):
            pos = msg.pose.pose.position
            p.append([pos.x, pos.y, pos.z])
    p = np.array(p)
    trajs.append(p)
    closure = float(np.linalg.norm(p[-1] - p[0]))
    peak = float(np.max(np.linalg.norm(p - p[0], axis=1)))
    print(f"[Det Run #{run_idx}] elapsed={dt:.1f}s, frames={len(p)}, closure={closure:.6f} m ({closure/140*100:.3f}%), peak={peak:.6f} m", flush=True)

n_min = min(len(x) for x in trajs)
d12 = float(np.max(np.linalg.norm(trajs[0][:n_min] - trajs[1][:n_min], axis=1)))
d13 = float(np.max(np.linalg.norm(trajs[0][:n_min] - trajs[2][:n_min], axis=1)))
print(f"\n=== DETERMINISM CHECK ===")
print(f"Max trajectory diff Run1 vs Run2: {d12:.9f} m")
print(f"Max trajectory diff Run1 vs Run3: {d13:.9f} m")
