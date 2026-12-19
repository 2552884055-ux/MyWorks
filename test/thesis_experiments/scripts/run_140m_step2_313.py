#!/usr/bin/env python3
"""
Step 2 (strictly sequential, 1.0x real-time):
Run fastlio_geometry_probe on the new 140 m tunnel flight bag for both:
  1. Pure FAST-LIO2 (radar_en:=false)
  2. Joint IESKF (radar_en:=true)
Saves per-frame Hessian eigenvalue CSVs under:
  /home/orangepi/MyWorks/test/thesis_experiments/3.1.3_geometry_degeneracy/
"""
import os
import shutil
import subprocess
import time

BAG_IN = "/home/orangepi/MyWorks/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_140m_20261218_201930.bag"
PROBE = "/home/orangepi/MyWorks/logs/geometric-degeneracy/probe/fastlio_geometry_probe"
OUT_DIR = "/home/orangepi/MyWorks/test/thesis_experiments/3.1.3_geometry_degeneracy"
CODEX_EXP01 = "/home/orangepi/MyWorks/test/integration/mid360_reve/report/thesis_experiments_codex/exp01_degeneracy"
os.makedirs(OUT_DIR, exist_ok=True)

# Copy indoor reference CSVs (unchanged indoor scene)
for fn in ["indoor_air_per_frame.csv", "indoor_ground_per_frame.csv"]:
    src = os.path.join(CODEX_EXP01, fn)
    if os.path.exists(src):
        shutil.copy2(src, os.path.join(OUT_DIR, fn))


def run_probe(name, radar_en, port, csv_name):
    csv_path = os.path.join(OUT_DIR, csv_name)
    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"
    setup = "source /opt/ros/noetic/setup.bash && source /home/orangepi/MyWorks/devel/setup.bash"
    cmd = (
        f"{setup} && roslaunch -p {port} "
        f"/home/orangepi/MyWorks/test/integration/mid360_reve/replay_geometry.launch "
        f"probe:={PROBE} csv:={csv_path} bag_path:={BAG_IN} "
        f"radar_en:={'true' if radar_en else 'false'} rate:=1.0"
    )
    print(f"\n[3.1.3 {name}] Running geometry probe (radar_en={radar_en}) on port {port}...", flush=True)
    t0 = time.time()
    # roslaunch exits automatically when required rosbag_play finishes
    res = subprocess.run(["bash", "-c", cmd], env=env)
    print(f"[3.1.3 {name}] Finished in {time.time()-t0:.1f}s (rc={res.returncode}), csv exists={os.path.exists(csv_path)}", flush=True)
    time.sleep(3.0)


if __name__ == "__main__":
    run_probe("tunnel_lidar", radar_en=False, port=11621, csv_name="tunnel_lidar_per_frame.csv")
    run_probe("tunnel_joint", radar_en=True, port=11622, csv_name="tunnel_joint_per_frame.csv")
    print("ALL STEP 2 (3.1.3) PROBE RUNS COMPLETED.")
