#!/usr/bin/env python3
"""
Test covariance_scale=2.0 (temporary rosparam override, mid360.yaml untouched)
on the 140 m real-flight tunnel bag at 1.0x real-time to check NIS & localization impact.
"""
import os
import re
import signal
import subprocess
import time
import numpy as np
import rosbag

BAG_IN = "/home/orangepi/MyWorks/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_140m_20261218_201930.bag"
RUN_DIR = "/home/orangepi/MyWorks/test/thesis_experiments/6.2.4_tunnel_localization_gt/runs/joint_ieskf_cov2"
ROSCONSOLE_CFG = "/tmp/rosconsole_fastlio_debug.conf"
os.makedirs(RUN_DIR, exist_ok=True)
with open(ROSCONSOLE_CFG, "w") as f:
    f.write("log4j.logger.ros=INFO\nlog4j.logger.ros.fast_lio_global=DEBUG\n")

PORT = 11631
bag_out = os.path.join(RUN_DIR, "odom.bag")
log_out = os.path.join(RUN_DIR, "laserMapping.log")
env = os.environ.copy()
env["ROS_MASTER_URI"] = f"http://127.0.0.1:{PORT}"
env["ROS_IP"] = "127.0.0.1"
env["ROSCONSOLE_CONFIG_FILE"] = ROSCONSOLE_CFG
setup = "source /opt/ros/noetic/setup.bash && source /home/orangepi/MyWorks/devel/setup.bash"

roscore = subprocess.Popen(
    ["bash", "-c", f"{setup} && roscore -p {PORT}"],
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
    f"rosparam set /radar/radar_en true && "
    f"rosparam set /radar/covariance_scale 2.0"
)
subprocess.run(["bash", "-c", init_cmd], env=env, check=True)

log_f = open(log_out, "w")
mapper = subprocess.Popen(
    ["bash", "-c", f"{setup} && rosrun fast_lio_global fastlio_mapping_global __name:=laserMapping"],
    env=env, stdout=log_f, stderr=subprocess.STDOUT, preexec_fn=os.setsid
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
    log_f.close()

# Quick summary
t, p = [], []
with rosbag.Bag(bag_out) as bag:
    for _, msg, _ in bag.read_messages(topics=["/Odometry"]):
        t.append(msg.header.stamp.to_sec())
        pos = msg.pose.pose.position
        p.append([pos.x, pos.y, pos.z])
p = np.array(p)
closure = float(np.linalg.norm(p[-1] - p[0]))
peak_d = float(np.max(np.linalg.norm(p - p[0], axis=1)))
txt = open(log_out, errors="ignore").read()
acc, recov, rej = [], [], []
for line in txt.splitlines():
    m = re.search(r"chi2=([0-9.]+)", line)
    if not m: continue
    c = float(m.group(1))
    if "accepted" in line.lower():
        (recov if ("recover" in line.lower() or c > 16.0) else acc).append(c)
    elif "rejected" in line.lower():
        rej.append(c)
all_c = acc + recov + rej
print(f"\n=== RESULT covariance_scale=2.0 ===")
print(f"3D closure = {closure:.3f} m ({closure/140.0*100:.2f}%), peak_3d_dist = {peak_d:.3f} m")
print(f"Chi2: total={len(all_c)}, norm_acc={len(acc)}, recov={len(recov)}, rej={len(rej)}, pass={(len(acc)+len(recov))/max(1,len(all_c))*100:.2f}%, med_NIS={np.median(all_c):.2f}")
