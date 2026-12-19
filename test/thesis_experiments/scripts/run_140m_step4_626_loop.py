#!/usr/bin/env python3
"""
Step 4 (6.2.6): Run body_kinematics.py + loop_backend.py (_search_radius:=8.0)
on the recorded 1.0x Joint IESKF output bag (140 m real-flight tunnel bag)
to verify loop closure accuracy, pose-graph optimization timing, REP-105 local continuity,
and post-loop 29-marker along-track error reduction!
"""
import os
import signal
import subprocess
import time

BAG_IN = "/home/orangepi/MyWorks/test/thesis_experiments/6.2.4_tunnel_localization_gt/runs/joint_ieskf/odom.bag"
OUT_DIR = "/home/orangepi/MyWorks/test/thesis_experiments/6.2.6_loop_rep105"
RUN_DIR = os.path.join(OUT_DIR, "runs")
os.makedirs(RUN_DIR, exist_ok=True)

PORT = 11641
bag_out = os.path.join(RUN_DIR, "loop_rep105.bag")
log_out = os.path.join(RUN_DIR, "loop_backend.log")

env = os.environ.copy()
env["ROS_MASTER_URI"] = f"http://127.0.0.1:{PORT}"
env["ROS_IP"] = "127.0.0.1"
setup = "source /opt/ros/noetic/setup.bash && source /home/orangepi/MyWorks/devel/setup.bash"

print(f"[6.2.6] Starting roscore on port {PORT}...", flush=True)
roscore = subprocess.Popen(
    ["bash", "-c", f"{setup} && roscore -p {PORT}"],
    env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
)
time.sleep(3.0)

subprocess.run(
    ["bash", "-c", f"{setup} && rosparam set /use_sim_time true && rosparam load $(rospack find fast_lio_global)/config/mid360.yaml"],
    env=env, check=True
)

print("[6.2.6] Starting body_kinematics.py and loop_backend.py (_search_radius:=8.0)...", flush=True)
kin = subprocess.Popen(
    ["bash", "-c", f"{setup} && rosrun fast_lio_global body_kinematics.py __name:=body_kinematics"],
    env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
)
log_f = open(log_out, "w")
loop_node = subprocess.Popen(
    ["bash", "-c", f"{setup} && rosrun fast_lio_global loop_backend.py __name:=loop_backend _search_radius:=8.0"],
    env=env, stdout=log_f, stderr=subprocess.STDOUT, preexec_fn=os.setsid
)
time.sleep(2.5)

print(f"[6.2.6] Recording topics to {bag_out}...", flush=True)
rec = subprocess.Popen(
    ["bash", "-c",
     f"{setup} && rosbag record -O {bag_out} "
     f"/Odometry /body_odometry /loop_backend/global_pose /loop_backend/path /loop_backend/home /loop_backend/home_match /tf"],
    env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
)
time.sleep(1.5)

t0 = time.time()
BAG_RAW = "/tmp/imu_140m.bag"
print("[6.2.6] Replaying 140m Joint IESKF odom+cloud + /livox/imu at 2.0x...", flush=True)
play_cmd = f"{setup} && rosbag play --clock -r 2.0 {BAG_IN} {BAG_RAW} --topics /Odometry /cloud_registered /livox/imu"
try:
    subprocess.run(["bash", "-c", play_cmd], env=env, check=True)
    time.sleep(3.0)
finally:
    print(f"[6.2.6] Playback done in {time.time()-t0:.1f}s. Shutting down...", flush=True)
    for proc in [rec, loop_node, kin, roscore]:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except Exception:
            pass
    for proc in [rec, loop_node, kin, roscore]:
        try:
            proc.wait(timeout=15)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
    log_f.close()
print("[6.2.6] Completed!", flush=True)
