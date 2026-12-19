#!/usr/bin/env python3
"""Step 1: Measure real STM32 four-way ToF serial frame rate, jitter, and ROS limiter latency."""

import csv
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np

REPO_ROOT = "/home/orangepi/MyWorks"
OUT_DIR = os.path.join(REPO_ROOT, "test/tof/braking_verification/data")


def ros_env(port):
    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"
    env["DISABLE_ROS1_EOL_WARNINGS"] = "1"
    return env


def start_proc(cmd, env, log_path):
    full = f"source /opt/ros/noetic/setup.bash && source {REPO_ROOT}/devel/setup.bash && exec {cmd}"
    lf = open(log_path, "w", encoding="utf-8")
    p = subprocess.Popen(["bash", "-lc", full], env=env, stdout=lf, stderr=subprocess.STDOUT,
                         preexec_fn=os.setsid)
    return p, lf


def stop_proc(p, lf):
    if p is None:
        return
    try:
        if p.poll() is None:
            os.killpg(os.getpgid(p.pid), signal.SIGINT)
            try:
                p.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                p.wait(timeout=2.0)
    except ProcessLookupError:
        pass
    if lf is not None:
        lf.close()


def main():
    port_ros = 11541
    serial_dev = "/dev/ttyUSB0"
    duration_s = 12.0
    os.makedirs(OUT_DIR, exist_ok=True)
    log_dir = "/home/orangepi/.gemini/antigravity/brain/79bfbc1c-41ff-4ad9-8381-d51e306340ee/scratch/tof_hw_lat"
    os.makedirs(log_dir, exist_ok=True)

    probe_py = os.path.join(log_dir, "hw_probe.py")
    with open(probe_py, "w", encoding="utf-8") as f:
        f.write(
            '''#!/usr/bin/env python3
import json, math, sys, time
import rospy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Range

out_json = sys.argv[1]
duration_s = float(sys.argv[2])

rospy.init_node("tof_hw_latency_probe")
vel_pub = rospy.Publisher("/test_velocity", TwistStamped, queue_size=5)

tof_stamps = {d: [] for d in ("front", "rear", "left", "right")}
tof_recv = {d: [] for d in ("front", "rear", "left", "right")}
tof_ranges = {d: [] for d in ("front", "rear", "left", "right")}
lim_stamps = []
lim_recv = []
lim_vx = []
lim_age_ms = []
last_front_recv = [None]
last_cmd_send = [None]
cmd_to_lim_ms = []

def make_cb(d):
    def cb(msg):
        now = time.perf_counter()
        tof_stamps[d].append(msg.header.stamp.to_sec())
        tof_recv[d].append(now)
        tof_ranges[d].append(float(msg.range) if math.isfinite(msg.range) else -1.0)
        if d == "front":
            last_front_recv[0] = now
    return cb

for d in ("front", "rear", "left", "right"):
    rospy.Subscriber("/tof/" + d, Range, make_cb(d), queue_size=10)

def on_lim(msg):
    now = time.perf_counter()
    lim_stamps.append(msg.header.stamp.to_sec())
    lim_recv.append(now)
    lim_vx.append(float(msg.twist.linear.x))
    if last_front_recv[0] is not None:
        lim_age_ms.append((now - last_front_recv[0]) * 1000.0)
    if last_cmd_send[0] is not None:
        cmd_to_lim_ms.append((now - last_cmd_send[0]) * 1000.0)

rospy.Subscriber("/tof/limited_velocity", TwistStamped, on_lim, queue_size=10)
rospy.sleep(1.5)

t0 = time.perf_counter()
rate = rospy.Rate(50)
while (time.perf_counter() - t0) < duration_s and not rospy.is_shutdown():
    tw = TwistStamped()
    tw.header.stamp = rospy.Time.now()
    tw.header.frame_id = "base_link"
    tw.twist.linear.x = 0.30
    last_cmd_send[0] = time.perf_counter()
    vel_pub.publish(tw)
    rate.sleep()

with open(out_json, "w") as f:
    json.dump({
        "tof_stamps": tof_stamps,
        "tof_recv": tof_recv,
        "tof_ranges": tof_ranges,
        "lim_stamps": lim_stamps,
        "lim_recv": lim_recv,
        "lim_vx": lim_vx,
        "lim_age_ms": lim_age_ms,
        "cmd_to_lim_ms": cmd_to_lim_ms,
    }, f)
'''
        )

    env = ros_env(port_ros)
    procs = []
    raw_json = os.path.join(log_dir, "raw_hw.json")
    try:
        p_core, lf_core = start_proc(f"roscore -p {port_ros}", env, os.path.join(log_dir, "roscore.log"))
        procs.append((p_core, lf_core))
        for _ in range(40):
            r = subprocess.run(
                ["bash", "-lc", "source /opt/ros/noetic/setup.bash && rosparam list"],
                env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            )
            if r.returncode == 0:
                break
            time.sleep(0.2)

        p_ser, lf_ser = start_proc(
            f"roslaunch tof_velocity_guard serial_range.launch port:={serial_dev} baud:=115200 protocol:=tof1 max_range:=2.0",
            env, os.path.join(log_dir, "serial.log"),
        )
        procs.append((p_ser, lf_ser))
        p_lim, lf_lim = start_proc(
            "roslaunch tof_velocity_guard velocity_limiter.launch input_type:=twist_stamped "
            "input_topic:=/test_velocity output_topic:=/tof/limited_velocity "
            "stop_distance:=0.35 slow_distance:=0.9 max_horizontal_speed:=0.3 range_timeout:=0.2",
            env, os.path.join(log_dir, "limiter.log"),
        )
        procs.append((p_lim, lf_lim))
        time.sleep(2.0)

        subprocess.run(
            ["bash", "-lc", f"source /opt/ros/noetic/setup.bash && source {REPO_ROOT}/devel/setup.bash && python3 {probe_py} {raw_json} {duration_s}"],
            env=env, check=True, timeout=35,
        )
    finally:
        for p, lf in reversed(procs):
            stop_proc(p, lf)

    with open(raw_json, "r") as f:
        d = json.load(f)

    # Analyze real hardware frame periods & ROS limiter response latency
    ft = np.array(d["tof_recv"]["front"], dtype=float)
    f_dt_ms = np.diff(ft) * 1000.0 if len(ft) > 1 else np.array([])
    f_rng = np.array(d["tof_ranges"]["front"], dtype=float)
    cmd_lim = np.array(d["cmd_to_lim_ms"], dtype=float)
    lim_age = np.array(d["lim_age_ms"], dtype=float)

    hz = (len(ft) - 1) / (ft[-1] - ft[0]) if len(ft) > 1 else 0.0
    # Frame-age contribution (average half-period + worst-case full period) + serial+ROS+control processing
    metrics = {
        "device": serial_dev,
        "duration_s": duration_s,
        "front_frames": int(len(ft)),
        "rear_frames": int(len(d["tof_recv"]["rear"])),
        "left_frames": int(len(d["tof_recv"]["left"])),
        "right_frames": int(len(d["tof_recv"]["right"])),
        "limiter_frames": int(len(d["lim_recv"])),
        "measured_hz": float(hz),
        "frame_period_mean_ms": float(np.mean(f_dt_ms)) if len(f_dt_ms) else None,
        "frame_period_median_ms": float(np.median(f_dt_ms)) if len(f_dt_ms) else None,
        "frame_period_p95_ms": float(np.percentile(f_dt_ms, 95)) if len(f_dt_ms) else None,
        "frame_period_max_ms": float(np.max(f_dt_ms)) if len(f_dt_ms) else None,
        "cmd_to_limiter_mean_ms": float(np.mean(cmd_lim)) if len(cmd_lim) else None,
        "cmd_to_limiter_p95_ms": float(np.percentile(cmd_lim, 95)) if len(cmd_lim) else None,
        "cmd_to_limiter_max_ms": float(np.max(cmd_lim)) if len(cmd_lim) else None,
        "tof_age_at_limiter_mean_ms": float(np.mean(lim_age)) if len(lim_age) else None,
        "tof_age_at_limiter_p95_ms": float(np.percentile(lim_age, 95)) if len(lim_age) else None,
        "front_range_min_m": float(np.min(f_rng[f_rng >= 0])) if np.any(f_rng >= 0) else None,
        "front_range_max_m": float(np.max(f_rng[f_rng >= 0])) if np.any(f_rng >= 0) else None,
        # Budget breakdown explaining tau_d = 0.30 s (300 ms)
        "budget_explanation": {
            "tof_sensor_integration_and_uart_ms": float(np.percentile(f_dt_ms, 95)) if len(f_dt_ms) else None,
            "ros_limiter_processing_p95_ms": float(np.percentile(cmd_lim, 95)) if len(cmd_lim) else None,
            "px4ctrl_100hz_cycle_ms": 10.0,
            "actuator_and_attitude_lag_budget_ms": 150.0,
            "configured_braking_delay_ms": 300.0,
        },
    }

    with open(os.path.join(OUT_DIR, "hardware_latency.json"), "w", encoding="utf-8") as f:
        json.dump(metrics, f, indent=2, ensure_ascii=False)
    np.savez_compressed(
        os.path.join(OUT_DIR, "hardware_latency.npz"),
        front_recv_s=ft, front_dt_ms=f_dt_ms, front_range_m=f_rng,
        cmd_to_lim_ms=cmd_lim, tof_age_at_lim_ms=lim_age,
    )
    with open(os.path.join(OUT_DIR, "hardware_latency.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["frame_idx", "dt_ms", "front_range_m"])
        for i in range(len(f_dt_ms)):
            w.writerow([i, f"{f_dt_ms[i]:.3f}", f"{f_rng[i+1]:.4f}"])

    print(json.dumps(metrics, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
