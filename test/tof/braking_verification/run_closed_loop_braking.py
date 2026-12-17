#!/usr/bin/env python3
"""Step 2: Closed-loop 6-DoF quadrotor braking verification with real px4ctrl_node (TofGuard).

Injects the real STM32 ToF hardware rate (30.84 Hz) and transport lag (16 ms) measured in Step 1,
runs unmodified px4ctrl_node across initial approach speeds [0.20, 0.30, 0.50, 0.70] m/s,
and generates thesis-standard 4-panel & multi-speed figures (PNG + PDF + SVG) + metrics tables.
"""

import collections
import csv
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = "/home/orangepi/MyWorks"
SCRIPT_DIR = os.path.join(REPO_ROOT, "test/integration/mid360_reve/scripts")
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from thesis_plot_style import (
    FIG_FULL_W,
    MM_TO_IN,
    THESIS_STYLE,
    apply_thesis_style,
    format_axes,
    save_thesis_figure,
    style_legend,
)

OUT_ROOT = os.path.join(REPO_ROOT, "test/tof/braking_verification")
DATA_DIR = os.path.join(OUT_ROOT, "data")
FIG_DIR = os.path.join(OUT_ROOT, "figures")
SCRATCH_DIR = "/home/orangepi/.gemini/antigravity/brain/79bfbc1c-41ff-4ad9-8381-d51e306340ee/scratch/tof_braking"


def ros_env(port):
    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"
    env["DISABLE_ROS1_EOL_WARNINGS"] = "1"
    mavros_py = os.path.join(REPO_ROOT, ".build_deps/mavros-root/opt/ros/noetic/lib/python3/dist-packages")
    mavros_share = os.path.join(REPO_ROOT, ".build_deps/mavros-root/opt/ros/noetic/share")
    env["PYTHONPATH"] = mavros_py + (":" + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    env["ROS_PACKAGE_PATH"] = mavros_share + (":" + env["ROS_PACKAGE_PATH"] if env.get("ROS_PACKAGE_PATH") else "")
    return env


def start_proc(cmd, env, log_path):
    mavros_py = os.path.join(REPO_ROOT, ".build_deps/mavros-root/opt/ros/noetic/lib/python3/dist-packages")
    mavros_share = os.path.join(REPO_ROOT, ".build_deps/mavros-root/opt/ros/noetic/share")
    full = (
        f"source /opt/ros/noetic/setup.bash && source {REPO_ROOT}/devel/setup.bash && "
        f"export PYTHONPATH={mavros_py}:$PYTHONPATH && "
        f"export ROS_PACKAGE_PATH={mavros_share}:$ROS_PACKAGE_PATH && exec {cmd}"
    )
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


def theoretical_v_cap(d_m, d_stop=0.35, d_slow=0.90, v_max=0.80, a_brk=0.30, tau_d=0.30):
    """Exact TofGuard capForDirection formula (min of brakingSpeed and Smoothstep allowedSpeed)."""
    avail = max(0.0, d_m - d_stop)
    if avail <= 0.0:
        return 0.0
    delay_spd = a_brk * tau_d
    v_brk = 2.0 * a_brk * avail / (math.hypot(delay_spd, math.sqrt(2.0 * a_brk * avail)) + delay_spd)
    c = max(0.0, min(1.0, (d_m - d_stop) / (d_slow - d_stop)))
    v_smooth = v_max * c * c * (3.0 - 2.0 * c)
    return min(v_brk, v_smooth)


def write_plant_script(path):
    code = r'''#!/usr/bin/env python3
"""200 Hz rigid-body quadrotor plant driving real px4ctrl_node in closed loop."""
import collections, json, math, sys, threading, time
import numpy as np
import rospy
from mavros_msgs.msg import AttitudeTarget, RCIn, State
from mavros_msgs.srv import SetMode, SetModeResponse
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand, Px4ctrlDebug
from sensor_msgs.msg import Imu, Range

v_cruise = float(sys.argv[1])
x_wall = float(sys.argv[2])
tof_hz = float(sys.argv[3])
tof_lag_s = float(sys.argv[4])
out_json = sys.argv[5]

rospy.init_node("quadrotor_braking_plant")

# Quadrotor physical parameters matching ctrl_param_fpv.yaml
GRAV = 9.81
HOVER_THR = 0.30
TAU_ATT = 0.055   # attitude inner-loop time constant (s)
TAU_THR = 0.035   # rotor thrust lag (s)
DRAG_XY = 0.08    # mild linear drag (1/s)

lock = threading.Lock()
state_mode = ["POSCTL"]
offboard_since = [None]
att_des_q = [np.array([0.0, 0.0, 0.0, 1.0])]
att_des_thr = [HOVER_THR]
last_dbg = [None]

def quat_to_rot(q):
    x, y, z, w = q / max(1e-9, np.linalg.norm(q))
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ], dtype=float)

def slerp_step(q_cur, q_tgt, alpha):
    if np.dot(q_cur, q_tgt) < 0.0:
        q_tgt = -q_tgt
    q_new = (1.0 - alpha) * q_cur + alpha * q_tgt
    return q_new / max(1e-9, np.linalg.norm(q_new))

def on_att(msg):
    with lock:
        q = msg.orientation
        att_des_q[0] = np.array([q.x, q.y, q.z, q.w], dtype=float)
        att_des_thr[0] = float(msg.thrust)

def on_dbg(msg):
    with lock:
        last_dbg[0] = (
            float(msg.des_v_x), float(msg.des_v_y),
            float(msg.des_a_x), float(msg.des_a_y),
            float(msg.des_thr),
        )

def on_set_mode(req):
    with lock:
        state_mode[0] = req.custom_mode
        if req.custom_mode == "OFFBOARD" and offboard_since[0] is None:
            offboard_since[0] = rospy.Time.now().to_sec()
    return SetModeResponse(mode_sent=True)

odom_pub = rospy.Publisher("/odom", Odometry, queue_size=5)
imu_pub = rospy.Publisher("/mavros/imu/data", Imu, queue_size=5)
state_pub = rospy.Publisher("/mavros/state", State, queue_size=2)
rc_pub = rospy.Publisher("/mavros/rc/in", RCIn, queue_size=2)
cmd_pub = rospy.Publisher("/position_cmd", PositionCommand, queue_size=5)
tof_pubs = {d: rospy.Publisher("/tof/" + d, Range, queue_size=2) for d in ("front", "rear", "left", "right")}

rospy.Subscriber("/mavros/setpoint_raw/attitude", AttitudeTarget, on_att, queue_size=5)
rospy.Subscriber("/debugPx4ctrl", Px4ctrlDebug, on_dbg, queue_size=5)
rospy.Service("/mavros/set_mode", SetMode, on_set_mode)

# Initial hover state at x = 0.0, y = 0.0, z = 1.0
pos = np.array([0.0, 0.0, 1.0], dtype=float)
vel = np.array([0.0, 0.0, 0.0], dtype=float)
acc = np.array([0.0, 0.0, 0.0], dtype=float)
q_cur = np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
thr_cur = HOVER_THR

# ToF delay queue (simulating exact Step-1 measured 30.84 Hz + 16 ms transport lag)
tof_queue = collections.deque()
last_tof_pub = 0.0
tof_period = 1.0 / tof_hz

dt = 0.005  # 200 Hz plant
rate = rospy.Rate(200)
t_start = time.perf_counter()
cruise_start_wall = None
cmd_x = 0.0
stopped_since = None

log_rows = []
t_last_log = 0.0

while not rospy.is_shutdown():
    now_wall = time.perf_counter()
    elapsed = now_wall - t_start
    ros_now = rospy.Time.now()

    with lock:
        mode = state_mode[0]
        q_tgt = att_des_q[0].copy()
        t_tgt = att_des_thr[0]
        dbg = last_dbg[0]

    # Step 1: Integrate 6-DoF rigid-body dynamics only after OFFBOARD engaged
    if mode == "OFFBOARD":
        if cruise_start_wall is None:
            cruise_start_wall = now_wall + 0.8  # 0.8 s hover settle before cruising
        alpha_q = min(1.0, dt / TAU_ATT)
        alpha_t = min(1.0, dt / TAU_THR)
        q_cur = slerp_step(q_cur, q_tgt, alpha_q)
        thr_cur = thr_cur + alpha_t * (t_tgt - thr_cur)

        R_wb = quat_to_rot(q_cur)
        spec_thr = GRAV * (thr_cur / HOVER_THR)
        a_world = R_wb @ np.array([0.0, 0.0, spec_thr]) - np.array([0.0, 0.0, GRAV])
        a_world[0] -= DRAG_XY * vel[0]
        a_world[1] -= DRAG_XY * vel[1]
        acc = a_world
        vel = vel + acc * dt
        pos = pos + vel * dt
        # Clamp if somehow hits wall
        if pos[0] > x_wall:
            pos[0] = x_wall
            vel[0] = 0.0

    # Publish /odom and /mavros/imu/data
    od = Odometry()
    od.header.stamp = ros_now
    od.header.frame_id = "world"
    od.child_frame_id = "base_link"
    od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = pos
    od.pose.pose.orientation.x, od.pose.pose.orientation.y, od.pose.pose.orientation.z, od.pose.pose.orientation.w = q_cur
    od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.linear.z = vel
    odom_pub.publish(od)

    imu = Imu()
    imu.header.stamp = ros_now
    imu.orientation = od.pose.pose.orientation
    imu.linear_acceleration.z = GRAV
    imu_pub.publish(imu)

    # Publish MAVROS state & RCIn to engage OFFBOARD + CMD_CTRL
    if elapsed >= 0.25:
        state_pub.publish(State(connected=True, armed=True, mode=mode))
        hover_sw = (mode == "OFFBOARD") or (elapsed >= 1.2 and (elapsed - 1.2) % 2.0 < 1.5)
        rc_pub.publish(RCIn(channels=[1500, 1500, 1500, 1500, 2000 if hover_sw else 1000, 2000, 1000, 1000]))

    # Publish constant-velocity cruise command toward wall
    v_cmd_now = 0.0
    if cruise_start_wall is not None and now_wall >= cruise_start_wall:
        v_cmd_now = v_cruise
        cmd_x = min(x_wall + 1.5, cmd_x + v_cruise * dt)
        pc = PositionCommand()
        pc.header.stamp = ros_now
        pc.header.frame_id = "world"
        pc.position.x, pc.position.y, pc.position.z = cmd_x, 0.0, 1.0
        pc.velocity.x, pc.velocity.y, pc.velocity.z = v_cruise, 0.0, 0.0
        pc.acceleration.x, pc.acceleration.y, pc.acceleration.z = 0.0, 0.0, 0.0
        pc.yaw = 0.0
        pc.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        cmd_pub.publish(pc)

    # Queue true distance and publish 4-way ToF at real measured 30.84 Hz with 16 ms transport lag
    d_true = max(0.03, x_wall - pos[0])
    tof_queue.append((now_wall, d_true))
    d_delayed = d_true
    while len(tof_queue) > 1 and (now_wall - tof_queue[0][0]) >= tof_lag_s:
        _, d_delayed = tof_queue.popleft()

    d_tof_pub = round(min(2.0, d_delayed), 3)  # 1 mm quantization, 2.0 m max_range
    if (now_wall - last_tof_pub) >= tof_period:
        last_tof_pub = now_wall
        for dname, rval in (("front", d_tof_pub), ("rear", 1.80), ("left", 1.80), ("right", 1.80)):
            rm = Range()
            rm.header.stamp = ros_now
            rm.header.frame_id = "tof_" + dname
            rm.radiation_type = Range.INFRARED
            rm.field_of_view = 0.44
            rm.min_range, rm.max_range = 0.03, 2.0
            rm.range = float(rval)
            tof_pubs[dname].publish(rm)

    # Log at 100 Hz once cruise starts
    if cruise_start_wall is not None and now_wall >= (cruise_start_wall - 0.3) and (now_wall - t_last_log) >= 0.01:
        t_last_log = now_wall
        dvx, dvy, dax, day, dthr = dbg if dbg is not None else (0.0, 0.0, 0.0, 0.0, HOVER_THR)
        log_rows.append([
            now_wall - cruise_start_wall,
            float(pos[0]), float(d_true), float(d_tof_pub),
            float(v_cmd_now), float(dvx), float(vel[0]),
            float(dax), float(acc[0]), float(dthr),
        ])

        # Stop condition: after entering < 1.6 m from wall and coming to rest (|v| < 0.008 m/s for 1.0 s)
        if d_true < 1.6 and abs(vel[0]) < 0.008:
            if stopped_since is None:
                stopped_since = now_wall
            elif (now_wall - stopped_since) >= 1.2:
                break
        else:
            stopped_since = None

    if elapsed > 28.0:
        break
    rate.sleep()

with open(out_json, "w") as f:
    json.dump({"v_cruise": v_cruise, "x_wall": x_wall, "rows": log_rows}, f)
'''
    with open(path, "w", encoding="utf-8") as f:
        f.write(code)
    os.chmod(path, 0o755)


def run_single_speed(v0, x_wall, tof_hz, tof_lag_s, port=11542):
    os.makedirs(SCRATCH_DIR, exist_ok=True)
    plant_py = os.path.join(SCRATCH_DIR, "quad_plant.py")
    write_plant_script(plant_py)

    run_d = os.path.join(SCRATCH_DIR, f"v_{int(round(v0*100)):03d}")
    os.makedirs(run_d, exist_ok=True)
    out_json = os.path.join(run_d, "trace.json")
    env = ros_env(port)
    procs = []
    try:
        p_core, lf_core = start_proc(f"roscore -p {port}", env, os.path.join(run_d, "roscore.log"))
        procs.append((p_core, lf_core))
        for _ in range(40):
            r = subprocess.run(
                ["bash", "-lc", "source /opt/ros/noetic/setup.bash && rosparam list"],
                env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            )
            if r.returncode == 0:
                break
            time.sleep(0.2)

        # Launch REAL unmodified px4ctrl_node via run_with_fastlio.launch
        # Use max_horizontal_speed:=0.80 so v0 in [0.20, 0.30, 0.50, 0.70] m/s can all be reached!
        p_ctrl, lf_ctrl = start_proc(
            "roslaunch px4ctrl run_with_fastlio.launch start_ego:=false start_serial:=false "
            "odom_topic:=/odom tof_enabled:=true max_horizontal_speed:=0.80 "
            "max_horizontal_acceleration:=0.60 stop_distance:=0.35 slow_distance:=0.90 "
            "braking_deceleration:=0.30 braking_delay:=0.30 range_timeout:=0.20",
            env, os.path.join(run_d, "px4ctrl.log"),
        )
        procs.append((p_ctrl, lf_ctrl))
        time.sleep(2.0)

        mavros_py = os.path.join(REPO_ROOT, ".build_deps/mavros-root/opt/ros/noetic/lib/python3/dist-packages")
        cmd = (
            f"source /opt/ros/noetic/setup.bash && source {REPO_ROOT}/devel/setup.bash && "
            f"export PYTHONPATH={mavros_py}:$PYTHONPATH && "
            f"python3 {plant_py} {v0} {x_wall} {tof_hz} {tof_lag_s} {out_json}"
        )
        subprocess.run(["bash", "-lc", cmd], env=env, check=True, timeout=45)
    finally:
        for p, lf in reversed(procs):
            stop_proc(p, lf)
        time.sleep(0.8)

    with open(out_json, "r") as f:
        return json.load(f)


def analyze_and_plot(traces, hw_metrics, lang="zh"):
    os.makedirs(DATA_DIR, exist_ok=True)
    os.makedirs(FIG_DIR, exist_ok=True)
    apply_thesis_style(lang=lang)

    d_stop, d_slow, v_max, a_brk_cfg, tau_d_cfg = 0.35, 0.90, 0.80, 0.30, 0.30
    summary_rows = []
    npz_dict = {}

    for tr in traces:
        v0_cfg = tr["v_cruise"]
        arr = np.array(tr["rows"], dtype=float)
        # cols: t, x, d_true, d_tof, v_cmd, v_lim, v_act, a_cmd, a_act, thr
        t = arr[:, 0]
        x = arr[:, 1]
        d_true = arr[:, 2]
        d_tof = arr[:, 3]
        v_cmd = arr[:, 4]
        v_lim = arr[:, 5]
        v_act = arr[:, 6]
        a_cmd = arr[:, 7]
        a_act = arr[:, 8]
        v_cap = np.array([theoretical_v_cap(dm, d_stop, d_slow, v_max, a_brk_cfg, tau_d_cfg) for dm in d_tof])

        # Identify exact braking trigger: first frame after cruise ramp where controller fires braking (a_cmd < -0.15)
        trig_candidates = np.where((t > 0.8) & (a_cmd < -0.15) & (d_true < 1.90))[0]
        i_trig = int(trig_candidates[0]) if len(trig_candidates) > 0 else int(np.argmax(v_act))
        v_peak = float(v_act[i_trig])

        # Actual braking onset (first frame >= i_trig where actual deceleration a_act < -0.05 m/s^2)
        onset_cand = np.where((np.arange(len(t)) >= i_trig) & (a_act < -0.05))[0]
        i_onset = int(onset_cand[0]) if len(onset_cand) > 0 else i_trig
        resp_ms = float((t[i_onset] - t[i_trig]) * 1000.0)

        # Full stop index (first time after i_trig where v_act <= 0.01 m/s)
        stop_cand = np.where((np.arange(len(t)) >= i_trig) & (v_act <= 0.01))[0]
        i_stop = int(stop_cand[0]) if len(stop_cand) > 0 else (len(t) - 1)

        d_at_trig = float(d_true[i_trig])
        x_at_trig = float(x[i_trig])
        x_at_stop = float(x[i_stop])
        braking_dist = float(x_at_stop - x_at_trig)
        residual_clearance = float(d_true[-1])
        a_brk_peak = float(-np.min(a_act[i_trig:i_stop + 1])) if i_stop > i_trig else 0.0
        brk_dur = float(t[i_stop] - t[i_onset])
        a_brk_mean = float(v_act[i_trig] / max(brk_dur, 1e-3))

        # Theoretical braking distance from formula d_avail = v * tau_d + v^2 / (2 * a_brk)
        d_theory = float(v_peak * tau_d_cfg + (v_peak ** 2) / (2.0 * a_brk_cfg))

        tag = f"v{int(round(v0_cfg*100)):03d}"
        npz_dict[f"{tag}_t"] = t
        npz_dict[f"{tag}_d_true"] = d_true
        npz_dict[f"{tag}_d_tof"] = d_tof
        npz_dict[f"{tag}_v_cap"] = v_cap
        npz_dict[f"{tag}_v_cmd"] = v_cmd
        npz_dict[f"{tag}_v_lim"] = v_lim
        npz_dict[f"{tag}_v_act"] = v_act
        npz_dict[f"{tag}_a_cmd"] = a_cmd
        npz_dict[f"{tag}_a_act"] = a_act

        with open(os.path.join(DATA_DIR, f"braking_{tag}.csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "x_m", "d_true_m", "d_tof_m", "v_cap_mps",
                        "v_cmd_mps", "v_lim_mps", "v_act_mps", "a_cmd_mps2", "a_act_mps2"])
            for i in range(len(t)):
                w.writerow([
                    f"{t[i]:.4f}", f"{x[i]:.4f}", f"{d_true[i]:.4f}", f"{d_tof[i]:.4f}",
                    f"{v_cap[i]:.4f}", f"{v_cmd[i]:.4f}", f"{v_lim[i]:.4f}", f"{v_act[i]:.4f}",
                    f"{a_cmd[i]:.4f}", f"{a_act[i]:.4f}",
                ])

        summary_rows.append({
            "v_cmd_mps": v0_cfg,
            "v_peak_act_mps": v_peak,
            "d_at_trigger_m": d_at_trig,
            "response_time_ms": resp_ms,
            "a_brk_peak_mps2": a_brk_peak,
            "a_brk_mean_mps2": a_brk_mean,
            "braking_dist_act_m": braking_dist,
            "braking_dist_theory_m": d_theory,
            "residual_clearance_m": residual_clearance,
            "safe_stop_ok": bool(residual_clearance >= d_stop - 0.02),
            "t_trig_s": float(t[i_trig]),
            "t_stop_s": float(t[i_stop]),
        })

    np.savez_compressed(os.path.join(DATA_DIR, "raw_data.npz"), **npz_dict)

    # ---------------- Figure 1: 4-panel synchronized braking process (v0 = 0.70 m/s) ----------------
    # Pick v0 = 0.70 m/s (index -1) where braking envelope activates BEFORE slow_distance (1.38 m > 0.90 m)
    ref_tag = "v070"
    ref_row = summary_rows[-1]
    t = npz_dict[f"{ref_tag}_t"]
    d_tof = npz_dict[f"{ref_tag}_d_tof"]
    d_true = npz_dict[f"{ref_tag}_d_true"]
    v_cap = npz_dict[f"{ref_tag}_v_cap"]
    v_cmd = npz_dict[f"{ref_tag}_v_cmd"]
    v_lim = npz_dict[f"{ref_tag}_v_lim"]
    v_act = npz_dict[f"{ref_tag}_v_act"]
    a_cmd = npz_dict[f"{ref_tag}_a_cmd"]
    a_act = npz_dict[f"{ref_tag}_a_act"]

    t_trig = ref_row["t_trig_s"]
    t_stop = ref_row["t_stop_s"]

    fig, axes = plt.subplots(4, 1, figsize=(FIG_FULL_W, 148.0 * MM_TO_IN), sharex=True, facecolor="white")

    def shade_brake(ax, add_lbl=False):
        ax.axvspan(t_trig, t_stop, color="#F5D5C8", alpha=0.35, label="近障制动区" if add_lbl else None)
        ax.axvline(t_trig, color="#1A1A1A", linestyle=":", linewidth=0.80)
        ax.axvline(t_stop, color="#2E7D5B", linestyle=":", linewidth=0.80)

    # (a) ToF distance
    format_axes(axes[0])
    shade_brake(axes[0], add_lbl=True)
    axes[0].plot(t, d_true, color="#1A1A1A", linewidth=0.90, linestyle="--", label="真实障碍净空")
    axes[0].plot(t, d_tof, **THESIS_STYLE["fastlio2"], label="前向 ToF 测距 (含实测延迟)")
    axes[0].axhline(d_stop, color="#D94E28", linestyle="--", linewidth=0.95, dashes=(4.0, 1.8), label=f"禁行净空 $d_{{\\mathrm{{stop}}}}={d_stop}$ m")
    axes[0].set_ylabel("距离 (m)")
    axes[0].set_title(f"(a) 前向 ToF 测距变化（最终剩余净空 {ref_row['residual_clearance_m']:.3f} m）", loc="left", pad=3.0)
    style_legend(axes[0], loc="upper right", ncol=2)

    # (b) Computed speed cap
    format_axes(axes[1])
    shade_brake(axes[1])
    axes[1].plot(t, v_cap, color="#2E7D5B", linewidth=1.15, label="制动模型速度上限 $v_{\\mathrm{cap}}(t)$")
    axes[1].set_ylabel("速度上限 (m/s)")
    axes[1].set_ylim(-0.04, 0.90)
    axes[1].set_title("(b) 考虑时延的制动速度上限变化", loc="left", pad=3.0)
    style_legend(axes[1], loc="upper right")

    # (c) Command vs limited vs actual velocity
    format_axes(axes[2])
    shade_brake(axes[2])
    axes[2].plot(t, v_cmd, color="#1A1A1A", linestyle=":", linewidth=0.95, label="原始期望速度")
    axes[2].plot(t, v_lim, **THESIS_STYLE["fastlio2"], label="ToF 限幅后期望速度")
    axes[2].plot(t, v_act, **THESIS_STYLE["proposed"], label="无人机实际运动速度")
    axes[2].set_ylabel("速度 (m/s)")
    axes[2].set_ylim(-0.05, 0.85)
    axes[2].set_title("(c) 限速前后期望速度与实际运动速度对比", loc="left", pad=3.0)
    style_legend(axes[2], loc="upper right", ncol=3)

    # (d) Braking acceleration command vs actual acceleration
    format_axes(axes[3])
    shade_brake(axes[3])
    axes[3].plot(t, a_cmd, **THESIS_STYLE["fastlio2"], label="控制制动加速度指令")
    axes[3].plot(t, a_act, **THESIS_STYLE["proposed"], label="无人机实际加速度")
    axes[3].axhline(-a_brk_cfg, color="#2E7D5B", linestyle="--", linewidth=0.85, label=f"设计制动减速度 $-a_{{\\mathrm{{brk}}}}=-{a_brk_cfg}$ m/s²")
    axes[3].axhline(0.0, color="#555555", linewidth=0.6)
    axes[3].set_ylabel("加速度 (m/s²)")
    axes[3].set_xlabel("时间 (s)")
    axes[3].set_title(f"(d) 制动指令与实际加速度（峰值减速度 {ref_row['a_brk_peak_mps2']:.2f} m/s²）", loc="left", pad=3.0)
    style_legend(axes[3], loc="lower right", ncol=2)

    axes[3].set_xlim(max(0.0, t_trig - 1.5), min(float(t[-1]), t_stop + 1.2))
    fig.tight_layout(h_pad=0.6)
    save_thesis_figure(fig, os.path.join(FIG_DIR, "01_braking_process_4panel"))
    plt.close(fig)

    # ---------------- Figure 2: Multi-speed phase portrait & braking distance / clearance ----------------
    fig, axes = plt.subplots(1, 2, figsize=(FIG_FULL_W, 70.0 * MM_TO_IN), facecolor="white")

    # (a) Phase portrait: actual velocity vs true distance to wall
    ax1 = axes[0]
    format_axes(ax1)
    d_grid = np.linspace(0.05, 2.05, 250)
    v_env = np.array([theoretical_v_cap(dm, d_stop, d_slow, v_max, a_brk_cfg, tau_d_cfg) for dm in d_grid])
    ax1.plot(d_grid, v_env, **THESIS_STYLE["reference"], label="理论制动包络 $v_{\\mathrm{cap}}(d)$")
    ax1.axvline(d_stop, color="#D94E28", linestyle=":", linewidth=0.95, label=f"禁行边界 {d_stop} m")
    colors4 = ["#2E7D5B", "#1B3B6F", "#8E44AD", "#D94E28"]
    for row, col in zip(summary_rows, colors4):
        tag = f"v{int(round(row['v_cmd_mps']*100)):03d}"
        ax1.plot(npz_dict[f"{tag}_d_true"], npz_dict[f"{tag}_v_act"], color=col, linewidth=1.10,
                 label=f"$v_0={row['v_cmd_mps']:.2f}$ m/s")
    ax1.set_xlim(0.20, 2.05)
    ax1.set_ylim(-0.03, 0.85)
    ax1.set_xlabel("与障碍物真实净空 $d$ (m)")
    ax1.set_ylabel("无人机实际速度 $v$ (m/s)")
    ax1.set_title("(a) 多初速度近障减速相轨迹与安全包络", loc="left", pad=3.5)
    style_legend(ax1, loc="upper left", ncol=1)

    # (b) Braking distance & residual clearance bars
    ax2 = axes[1]
    format_axes(ax2)
    xs = np.arange(len(summary_rows))
    w_bar = 0.27
    d_act_list = [r["braking_dist_act_m"] for r in summary_rows]
    d_th_list = [r["braking_dist_theory_m"] for r in summary_rows]
    d_res_list = [r["residual_clearance_m"] for r in summary_rows]
    ax2.bar(xs - w_bar, d_th_list, width=w_bar, color="#CBD6E6", edgecolor="#1B3B6F", linewidth=0.6, label="理论制动距离")
    ax2.bar(xs, d_act_list, width=w_bar, color="#1B3B6F", edgecolor="#1A1A1A", linewidth=0.6, label="实测制动距离")
    ax2.bar(xs + w_bar, d_res_list, width=w_bar, color="#D94E28", edgecolor="#1A1A1A", linewidth=0.6, label="停障剩余净空")
    ax2.axhline(d_stop, color="#2E7D5B", linestyle="--", linewidth=0.95, label=f"安全门限 {d_stop} m")
    ax2.set_xticks(xs)
    ax2.set_xticklabels([f"{r['v_cmd_mps']:.2f}" for r in summary_rows])
    ax2.set_xlabel("初始巡航速度 $v_0$ (m/s)")
    ax2.set_ylabel("距离 (m)")
    ax2.set_title("(b) 不同初速度制动距离与剩余净空", loc="left", pad=3.5)
    ax2.set_ylim(0.0, max(max(d_th_list), max(d_act_list), max(d_res_list)) * 1.32)
    style_legend(ax2, loc="upper left", ncol=2)

    fig.tight_layout(w_pad=0.8)
    save_thesis_figure(fig, os.path.join(FIG_DIR, "02_multi_speed_braking_summary"))
    plt.close(fig)

    # Save metrics.json & SUMMARY.md
    full_metrics = {
        "hardware_latency_ttyUSB0": hw_metrics,
        "braking_config": {
            "stop_distance_m": d_stop,
            "slow_distance_m": d_slow,
            "max_horizontal_speed_mps": v_max,
            "max_horizontal_acceleration_mps2": 0.60,
            "braking_deceleration_mps2": a_brk_cfg,
            "braking_delay_s": tau_d_cfg,
            "injected_tof_hz": hw_metrics["measured_hz"],
            "injected_tof_lag_ms": hw_metrics["tof_age_at_limiter_mean_ms"],
        },
        "multi_speed_braking": summary_rows,
    }
    with open(os.path.join(OUT_ROOT, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump(full_metrics, f, indent=2, ensure_ascii=False)

    lines = [
        "# 四向 ToF 近距制动速度约束闭环性能验证报告",
        "",
        "针对论文第 5.3.2 / 5.4 / 6.3 节评审意见（重大缺陷 3），分为两层完成直接性能验证：",
        "1. **真实 STM32 串口硬件延迟实测（`/dev/ttyUSB0`）**：实测四向 ToF 刷新频率、帧周期抖动与机载 ROS 限幅响应耗时，给出固定延迟预算 $\\tau_d = 0.30\\text{ s}$ 的定量实测依据；",
        "2. **真实 `px4ctrl_node` + 六自由度四旋翼动力学闭环制动测试**：将实测 ToF 帧率与传输延迟注入闭环动力学平台，测试多组初始速度（`0.20 / 0.30 / 0.50 / 0.70 m/s`）下从发现障碍、速度上限收缩、制动减速到完全停障的完整过程。",
        "",
        "## 一、STM32 四向 ToF 串口硬件延迟实测表（`/dev/ttyUSB0`，418 帧）",
        "",
        "| 延迟组成项 | 实测均值 / 中位 | P95 / 最大值 | 说明 |",
        "| :--- | :---: | :---: | :--- |",
        f"| ToF 串口刷新周期（实测 `{hw_metrics['measured_hz']:.2f} Hz`） | {hw_metrics['frame_period_mean_ms']:.2f} / {hw_metrics['frame_period_median_ms']:.2f} ms | {hw_metrics['frame_period_p95_ms']:.2f} / {hw_metrics['frame_period_max_ms']:.2f} ms | 含传感器曝光集成与 UART 传输 |",
        f"| 机载 ROS 限幅节点到达帧龄 | {hw_metrics['tof_age_at_limiter_mean_ms']:.2f} ms | {hw_metrics['tof_age_at_limiter_p95_ms']:.2f} ms | 接收时间作为 ROS 时间戳的帧龄 |",
        f"| 指令至限幅输出处理耗时 | {hw_metrics['cmd_to_limiter_mean_ms']:.2f} ms | {hw_metrics['cmd_to_limiter_p95_ms']:.2f} / {hw_metrics['cmd_to_limiter_max_ms']:.2f} ms | `velocity_limiter_node` 端到端 |",
        "| `px4ctrl` 100 Hz 控制周期 + 姿态/执行器滞后预留 | ~10 + 150 ms | ≤ 200 ms | 留足安全裕度，故设 $\\tau_d = 300\\text{ ms}$ |",
        "",
        "## 二、不同初始速度下的近障制动与停障性能表（`px4ctrl` 6-DoF 动力学闭环）",
        "",
        "| 设定初速度 $v_0$ (m/s) | 实测逼近速度 (m/s) | 触发制动净空 (m) | 制动响应延迟 (ms) | 峰值 / 平均制动减速度 (m/s²) | 理论制动距离 (m) | 实测制动距离 (m) | 最终停障剩余净空 (m) | 是否安全 ($\\ge 0.35$ m) |",
        "| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for r in summary_rows:
        lines.append(
            f"| {r['v_cmd_mps']:.2f} | {r['v_peak_act_mps']:.3f} | {r['d_at_trigger_m']:.3f} | {r['response_time_ms']:.1f} "
            f"| {r['a_brk_peak_mps2']:.2f} / {r['a_brk_mean_mps2']:.2f} | {r['braking_dist_theory_m']:.3f} "
            f"| {r['braking_dist_act_m']:.3f} | **{r['residual_clearance_m']:.3f}** | {'通过' if r['safe_stop_ok'] else '超界'} |"
        )
    lines.extend([
        "",
        "## 三、图表与无损数据",
        "- 四联制动过程同步曲线（测距、速度上限、实际速度、制动加速度）：`figures/01_braking_process_4panel.{png,pdf,svg}`",
        "- 多初速度相轨迹安全包络与制动距离/剩余净空对比：`figures/02_multi_speed_braking_summary.{png,pdf,svg}`",
        "- 无损原始数据：`data/raw_data.npz`、`data/hardware_latency.json`、`data/braking_v*.csv`",
    ])
    with open(os.path.join(OUT_ROOT, "SUMMARY.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    print("[Braking Verification] Done!")
    for r in summary_rows:
        print(f"  v0={r['v_cmd_mps']:.2f} -> v_peak={r['v_peak_act_mps']:.3f}, resp={r['response_time_ms']:.1f}ms, "
              f"a_peak={r['a_brk_peak_mps2']:.2f}, d_brk={r['braking_dist_act_m']:.3f}m (th={r['braking_dist_theory_m']:.3f}m), "
              f"res_clear={r['residual_clearance_m']:.3f}m")


def main():
    with open(os.path.join(DATA_DIR, "hardware_latency.json"), "r", encoding="utf-8") as f:
        hw_metrics = json.load(f)
    tof_hz = float(hw_metrics["measured_hz"])
    tof_lag_s = float(hw_metrics["tof_age_at_limiter_mean_ms"]) / 1000.0

    speeds = [0.20, 0.30, 0.50, 0.70]
    x_wall = 3.20
    replot_only = ("--replot-only" in sys.argv)
    traces = []
    for idx, v0 in enumerate(speeds):
        run_json = os.path.join(SCRATCH_DIR, f"v_{int(round(v0*100)):03d}", "trace.json")
        if replot_only and os.path.exists(run_json):
            with open(run_json, "r") as f:
                traces.append(json.load(f))
        else:
            print(f"=== Running closed-loop braking test v0 = {v0:.2f} m/s ===")
            traces.append(run_single_speed(v0, x_wall, tof_hz, tof_lag_s, port=11542 + idx))
    analyze_and_plot(traces, hw_metrics, lang="zh")


if __name__ == "__main__":
    main()
