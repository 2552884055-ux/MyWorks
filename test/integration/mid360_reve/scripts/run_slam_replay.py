#!/usr/bin/env python3
"""Deterministic isolated-ROS-master replay runner for FAST_LIO_GLOBAL (+ optional loop_backend).

Never modifies mid360.yaml or any repo defaults; all parameter overrides are passed dynamically
to the isolated ROS parameter server.
"""

import argparse
import os
import shutil
import signal
import subprocess
import sys
import time

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
TIME_LOG_SRC = os.path.join(REPO_ROOT, "src/FAST_LIO_GLOBAL/Log/fast_lio_time_log.csv")


def ros_env(port):
    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"
    env["DISABLE_ROS1_EOL_WARNINGS"] = "1"
    return env


def run_ros_cmd(cmd, env, check=True):
    full = f"source /opt/ros/noetic/setup.bash && source {REPO_ROOT}/devel/setup.bash && {cmd}"
    return subprocess.run(["bash", "-lc", full], env=env, check=check,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def start_ros_proc(cmd, env, log_path):
    full = f"source /opt/ros/noetic/setup.bash && source {REPO_ROOT}/devel/setup.bash && exec {cmd}"
    lf = open(log_path, "w", encoding="utf-8")
    p = subprocess.Popen(["bash", "-lc", full], env=env, stdout=lf, stderr=subprocess.STDOUT,
                         preexec_fn=os.setsid)
    return p, lf


def stop_proc(p, lf, sig=signal.SIGINT, timeout=8.0):
    if p is None:
        return
    try:
        if p.poll() is None:
            os.killpg(os.getpgid(p.pid), sig)
            try:
                p.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                p.wait(timeout=3.0)
    except ProcessLookupError:
        pass
    if lf is not None:
        lf.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--port", type=int, default=11511)
    ap.add_argument("--rate", type=float, default=1.0)
    ap.add_argument("--radar-en", type=str, default="true")
    ap.add_argument("--joint-en", type=str, default="true")
    ap.add_argument("--radar-frame", type=str, default="mmwave_radar")
    ap.add_argument("--delay-comp-en", type=str, default="true")
    ap.add_argument("--cov-scale", type=float, default=1.0)
    ap.add_argument("--degen-ratio-hi", type=float, default=0.0)
    ap.add_argument("--runtime-log", action="store_true")
    ap.add_argument("--loop-backend", action="store_true")
    ap.add_argument("--record-cloud", action="store_true")
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    env = ros_env(args.port)

    if args.runtime_log and os.path.exists(TIME_LOG_SRC):
        os.remove(TIME_LOG_SRC)

    procs = []
    try:
        # 1. Start isolated roscore
        p_core, lf_core = start_ros_proc(f"roscore -p {args.port}", env, os.path.join(args.out_dir, "roscore.log"))
        procs.append((p_core, lf_core))
        for _ in range(40):
            r = run_ros_cmd("rosparam list", env, check=False)
            if r.returncode == 0:
                break
            time.sleep(0.25)
        else:
            raise RuntimeError(f"roscore on port {args.port} failed to start")

        # 2. Load mid360.yaml + exact 7 core mapping params + overrides
        param_cmds = [
            "rosparam set /use_sim_time true",
            f"rosparam load {REPO_ROOT}/src/FAST_LIO_GLOBAL/config/mid360.yaml",
            "rosparam set /feature_extract_enable false",
            "rosparam set /point_filter_num 3",
            "rosparam set /max_iteration 3",
            "rosparam set /filter_size_surf 0.5",
            "rosparam set /filter_size_map 0.5",
            "rosparam set /cube_side_length 1000",
            "rosparam set /pcd_save/pcd_save_en false",
            "rosparam set /publish/path_en true",
            "rosparam set /publish/scan_publish_en true",
            "rosparam set /publish/dense_publish_en true",
            f"rosparam set /runtime_pos_log_enable {'true' if args.runtime_log else 'false'}",
            f"rosparam set /radar/radar_en {args.radar_en}",
            f"rosparam set /radar/joint_update_en {args.joint_en}",
            f"rosparam set /radar/frame_id {args.radar_frame}",
            f"rosparam set /radar/delay_comp_en {args.delay_comp_en}",
            f"rosparam set /radar/covariance_scale {args.cov_scale}",
            f"rosparam set /radar/degen_ratio_hi {args.degen_ratio_hi}",
        ]
        run_ros_cmd(" && ".join(param_cmds), env, check=True)

        # 3. Start laserMapping
        p_lio, lf_lio = start_ros_proc(
            "rosrun fast_lio_global fastlio_mapping_global __name:=laserMapping",
            env,
            os.path.join(args.out_dir, "laserMapping.log"),
        )
        procs.append((p_lio, lf_lio))

        # 4. Optional body_kinematics + loop_backend
        if args.loop_backend:
            p_bk, lf_bk = start_ros_proc(
                "rosrun fast_lio_global body_kinematics.py __name:=body_kinematics",
                env,
                os.path.join(args.out_dir, "body_kinematics.log"),
            )
            procs.append((p_bk, lf_bk))
            p_lb, lf_lb = start_ros_proc(
                "rosrun fast_lio_global loop_backend.py __name:=loop_backend",
                env,
                os.path.join(args.out_dir, "loop_backend.log"),
            )
            procs.append((p_lb, lf_lb))

        time.sleep(2.5)

        # 5. Start rosbag record
        topics = ["/Odometry", "/tf", "/tf_static"]
        if args.loop_backend:
            topics += [
                "/body_odometry",
                "/loop_backend/global_pose",
                "/loop_backend/home",
                "/loop_backend/home_match",
                "/loop_backend/path",
            ]
        if args.record_cloud:
            topics += ["/cloud_registered"]
        out_bag = os.path.join(args.out_dir, "output.bag")
        p_rec, lf_rec = start_ros_proc(
            f"rosbag record -O {out_bag} {' '.join(topics)}",
            env,
            os.path.join(args.out_dir, "rosbag_record.log"),
        )
        procs.append((p_rec, lf_rec))
        time.sleep(1.5)

        # 6. Play input bag
        play_cmd = (
            f"rosbag play --clock -r {args.rate} {args.bag} "
            "--topics /livox/lidar /livox/imu /reve/velocity"
        )
        r_play = run_ros_cmd(play_cmd, env, check=True)
        with open(os.path.join(args.out_dir, "rosbag_play.log"), "w", encoding="utf-8") as f:
            f.write(r_play.stdout)

        # Drain pipeline
        time.sleep(3.5 if args.loop_backend else 2.0)

        # Stop recorder first so bag closes cleanly
        stop_proc(p_rec, lf_rec, sig=signal.SIGINT, timeout=10.0)
        procs.remove((p_rec, lf_rec))

        # Stop laserMapping cleanly with SIGINT so runtime_pos_log flushes
        stop_proc(p_lio, lf_lio, sig=signal.SIGINT, timeout=10.0)
        procs.remove((p_lio, lf_lio))

        if args.runtime_log and os.path.exists(TIME_LOG_SRC):
            shutil.copy2(TIME_LOG_SRC, os.path.join(args.out_dir, "fast_lio_time_log.csv"))
            os.remove(TIME_LOG_SRC)

        print(f"[run_slam_replay] Completed -> {args.out_dir}")
    finally:
        for p, lf in reversed(procs):
            stop_proc(p, lf, sig=signal.SIGINT, timeout=5.0)


if __name__ == "__main__":
    main()
