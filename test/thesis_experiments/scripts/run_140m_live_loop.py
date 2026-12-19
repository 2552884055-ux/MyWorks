#!/usr/bin/env python3
"""
Run full real-time pipeline (fastlio_mapping_global + body_kinematics + loop_backend)
at 1.0x on the 140 m flight bag with default INFO logging (no DEBUG spam) so frontend
and backend run smoothly together, then compute 29-marker pre-loop & post-loop metrics.
"""
import os
import signal
import subprocess
import time

BAG_IN = "/home/orangepi/MyWorks/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_140m_20261218_201930.bag"
OUT_DIR = "/home/orangepi/MyWorks/test/thesis_experiments/6.2.6_loop_rep105/runs/live_loop_140m"
os.makedirs(OUT_DIR, exist_ok=True)
bag_out = os.path.join(OUT_DIR, "live_loop.bag")
log_out = os.path.join(OUT_DIR, "launch.log")

PORT = 11661
env = os.environ.copy()
env["ROS_MASTER_URI"] = f"http://127.0.0.1:{PORT}"
env["ROS_IP"] = "127.0.0.1"
setup = "source /opt/ros/noetic/setup.bash && source /home/orangepi/MyWorks/devel/setup.bash"

print(f"[Live Loop 140m] Launching replay_rviz.launch (rviz:=false, loop_backend:=true) on port {PORT}...", flush=True)
log_f = open(log_out, "w")
launch = subprocess.Popen(
    ["bash", "-c",
     f"{setup} && roslaunch -p {PORT} "
     f"/home/orangepi/MyWorks/test/integration/mid360_reve/replay_rviz.launch "
     f"bag_path:={BAG_IN} radar_frame:=mmwave_radar radar_en:=true loop_backend:=true "
     f"rviz:=false viz_cloud:=false rate:=1.0 delay:=4.0"],
    env=env, stdout=log_f, stderr=subprocess.STDOUT, preexec_fn=os.setsid
)
time.sleep(3.0)

rec = subprocess.Popen(
    ["bash", "-c",
     f"{setup} && rosbag record -O {bag_out} "
     f"/Odometry /body_odometry /loop_backend/global_pose /loop_backend/path /loop_backend/home /loop_backend/home_match"],
    env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
)

# Wait for bag playback (~228s + 4s delay + 4s buffer)
t0 = time.time()
while time.time() - t0 < 245.0:
    if launch.poll() is not None:
        break
    time.sleep(2.0)

print(f"[Live Loop 140m] Stopping cleanly after {time.time()-t0:.1f}s...", flush=True)
for proc in [rec, launch]:
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except Exception:
        pass
for proc in [rec, launch]:
    try:
        proc.wait(timeout=15)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            pass
log_f.close()
print("[Live Loop 140m] Done!", flush=True)
