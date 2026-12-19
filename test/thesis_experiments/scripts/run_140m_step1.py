#!/usr/bin/env python3
"""
Step 1 (strictly sequential, 1.0x real-time):
Run Pure FAST-LIO2 (radar_en:=false) and Joint IESKF (radar_en:=true, default)
on the new 140 m real-flight tunnel bag:
  /home/orangepi/MyWorks/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_140m_20261218_201930.bag
Saves recorded rosbags and logs under:
  /home/orangepi/MyWorks/test/thesis_experiments/6.2.4_tunnel_localization_gt/runs/
"""
import os
import signal
import subprocess
import time

BAG_IN = "/home/orangepi/MyWorks/src/FAST_LIO_GLOBAL/rosbags/mid360_reve_tunnel_140m_20261218_201930.bag"
OUT_ROOT = "/home/orangepi/MyWorks/test/thesis_experiments/6.2.4_tunnel_localization_gt/runs"
ROSCONSOLE_CFG = "/tmp/rosconsole_fastlio_debug.conf"

with open(ROSCONSOLE_CFG, "w") as f:
    f.write("log4j.logger.ros=INFO\nlog4j.logger.ros.fast_lio_global=DEBUG\n")


def run_one(name, radar_en, port):
    run_dir = os.path.join(OUT_ROOT, name)
    os.makedirs(run_dir, exist_ok=True)
    bag_out = os.path.join(run_dir, "odom.bag")
    log_out = os.path.join(run_dir, "laserMapping.log")

    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"
    env["ROSCONSOLE_CONFIG_FILE"] = ROSCONSOLE_CFG

    setup = "source /opt/ros/noetic/setup.bash && source /home/orangepi/MyWorks/devel/setup.bash"

    print(f"\n[{name}] Starting roscore on port {port}...", flush=True)
    roscore = subprocess.Popen(
        ["bash", "-c", f"{setup} && roscore -p {port}"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(3.0)

    # Set use_sim_time and load exact record_alignment.launch 7 core parameters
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
        f"rosparam set /radar/radar_en {'true' if radar_en else 'false'}"
    )
    subprocess.run(["bash", "-c", init_cmd], env=env, check=True)

    print(f"[{name}] Starting fastlio_mapping_global (radar_en={radar_en})...", flush=True)
    log_f = open(log_out, "w")
    mapper = subprocess.Popen(
        ["bash", "-c", f"{setup} && rosrun fast_lio_global fastlio_mapping_global __name:=laserMapping"],
        env=env, stdout=log_f, stderr=subprocess.STDOUT, preexec_fn=os.setsid
    )
    time.sleep(2.5)

    print(f"[{name}] Starting rosbag record -> {bag_out}", flush=True)
    rec = subprocess.Popen(
        ["bash", "-c", f"{setup} && rosbag record -O {bag_out} /Odometry /reve/velocity /path /cloud_registered"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    time.sleep(1.5)

    t0 = time.time()
    print(f"[{name}] Playing bag at 1.0x real-time (~224 s)...", flush=True)
    play_cmd = (
        f"{setup} && rosbag play --clock -r 1.0 {BAG_IN} "
        f"--topics /livox/lidar /livox/imu /reve/velocity /ti_mmwave/radar_scan_pcl"
    )
    try:
        subprocess.run(["bash", "-c", play_cmd], env=env, check=True)
        time.sleep(2.0)
    finally:
        print(f"[{name}] Finished playback in {time.time()-t0:.1f}s. Shutting down cleanly...", flush=True)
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
        time.sleep(2.0)
    print(f"[{name}] Done!\n", flush=True)


if __name__ == "__main__":
    run_one("pure_lio", radar_en=False, port=11611)
    run_one("joint_ieskf", radar_en=True, port=11612)
    print("ALL STEP 1 SEQUENTIAL RUNS COMPLETED.")
