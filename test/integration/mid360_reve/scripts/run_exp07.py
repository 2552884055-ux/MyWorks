#!/usr/bin/env python3
"""Run, analyze, and plot Exp 07:
  7.1 Turnaround ray-clearing vs no-ray-clearing occupancy grid & EGO-Planner trajectory
  7.2 Four-way ToF distance-to-speed-limit sweep (driving real tof_velocity_guard node)
  7.3 Full offline control pipeline (replay_ego_control.launch) + ToF timeout failsafe
"""

import argparse
import csv
import json
import math
import os
import signal
import struct
import subprocess
import sys
import time

import matplotlib.pyplot as plt
import numpy as np
import rosbag

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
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

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
REPORT_ROOT = os.path.join(REPO_ROOT, "test/integration/mid360_reve/report")
OUT_ROOT = os.path.join(REPORT_ROOT, "thesis_experiments_antigravity")
DST = os.path.join(OUT_ROOT, "exp07_planning_tof_control")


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


def run_cmd(cmd, env, check=True, timeout=60):
    full = f"source /opt/ros/noetic/setup.bash && source {REPO_ROOT}/devel/setup.bash && {cmd}"
    return subprocess.run(["bash", "-lc", full], env=env, check=check, timeout=timeout,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def stop_proc(p, lf, sig=signal.SIGINT, timeout=6.0):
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


def wait_roscore(env):
    for _ in range(40):
        if run_cmd("rosparam list", env, check=False).returncode == 0:
            return
        time.sleep(0.25)
    raise RuntimeError("roscore failed to start")


def quat_to_rpy_deg(qx, qy, qz, qw):
    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(sinp)
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny, cosy)
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


# ---------------------------------------------------------------------------
# Sub-test 7.1: Turnaround ray-clearing ON vs OFF on real ego_planner_node
# ---------------------------------------------------------------------------
def run_subtest_71(scratch_dir, port=11531):
    """Run real ego_planner_node twice (rolling_cloud=false vs true) with a drifted turnaround ghost wall."""
    results = {}
    helper_py = os.path.join(scratch_dir, "exp71_driver.py")
    with open(helper_py, "w", encoding="utf-8") as f:
        f.write(
            '''#!/usr/bin/env python3
import json, sys, time
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker
import sensor_msgs.point_cloud2 as pc2

out_json = sys.argv[1]
rospy.init_node("exp71_driver")
odom_pub = rospy.Publisher("/body_odometry", Odometry, queue_size=10)
cloud_pub = rospy.Publisher("/planning/cloud_registered", PointCloud2, queue_size=10)
goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=5)

occ_pts = []
traj_pts = []

def on_occ(msg):
    global occ_pts
    pts = list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True))
    occ_pts = pts

def on_traj(msg):
    global traj_pts
    if msg.points:
        traj_pts = [[p.x, p.y, p.z] for p in msg.points]

rospy.Subscriber("/grid_map/occupancy", PointCloud2, on_occ, queue_size=1)
rospy.Subscriber("/ego_planner_node/optimal_list", Marker, on_traj, queue_size=5)

def make_cloud(pts, stamp):
    hdr = rospy.Header(stamp=stamp, frame_id="planning_map")
    fields = [
        PointField("x", 0, PointField.FLOAT32, 1),
        PointField("y", 4, PointField.FLOAT32, 1),
        PointField("z", 8, PointField.FLOAT32, 1),
    ]
    return pc2.create_cloud(hdr, fields, pts)

def make_odom(x, y, z, stamp):
    m = Odometry()
    m.header.stamp = stamp
    m.header.frame_id = "planning_map"
    m.child_frame_id = "base_link"
    m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = x, y, z
    m.pose.pose.orientation.w = 1.0
    return m

# Tunnel side walls (y = +/- 1.8 m, x in [-1, 7.5], z in [0.0, 2.0])
wall_pts = []
for x in np.linspace(-1.0, 7.5, 44):
    for z in np.linspace(0.2, 1.8, 9):
        wall_pts.append((float(x), 1.8, float(z)))
        wall_pts.append((float(x), -1.8, float(z)))

# Phase 1: Ghost wall at x = 3.0 m (simulating drifted outbound portal/wall left in map)
ghost_pts = list(wall_pts)
for y in np.linspace(-1.5, 1.5, 31):
    for z in np.linspace(0.2, 1.8, 17):
        ghost_pts.append((3.0, float(y), float(z)))

# Phase 2: Return-leg clean tunnel scan (wide-angle rays sweep through x = 3.0 m to far end x = 6.5 m)
clear_pts = list(wall_pts)
for y in np.linspace(-3.6, 3.6, 73):
    for z in np.linspace(0.0, 2.0, 21):
        clear_pts.append((6.5, float(y), float(z)))

rospy.sleep(2.5)
# Publish Phase 1 (establish ghost wall) for 1.5 s
t_end = time.time() + 1.5
while time.time() < t_end and not rospy.is_shutdown():
    now = rospy.Time.now()
    odom_pub.publish(make_odom(0.0, 0.0, 1.0, now))
    cloud_pub.publish(make_cloud(ghost_pts, now))
    rospy.sleep(0.1)

# Publish Phase 2 (return-leg rays passing through ghost wall) for 5.0 s
t_end = time.time() + 5.0
while time.time() < t_end and not rospy.is_shutdown():
    now = rospy.Time.now()
    odom_pub.publish(make_odom(0.0, 0.0, 1.0, now))
    cloud_pub.publish(make_cloud(clear_pts, now))
    rospy.sleep(0.1)

# Publish goal at (5.5, 0.0, 1.0) and wait for EGO-Planner trajectory
for _ in range(3):
    g = PoseStamped()
    g.header.stamp = rospy.Time.now()
    g.header.frame_id = "planning_map"
    g.pose.position.x, g.pose.position.y, g.pose.position.z = 5.5, 0.0, 1.0
    g.pose.orientation.w = 1.0
    goal_pub.publish(g)
    rospy.sleep(0.2)

t_end = time.time() + 2.5
while time.time() < t_end and not rospy.is_shutdown():
    now = rospy.Time.now()
    odom_pub.publish(make_odom(0.0, 0.0, 1.0, now))
    cloud_pub.publish(make_cloud(clear_pts, now))
    rospy.sleep(0.1)

with open(out_json, "w") as f:
    json.dump({"occ_pts": occ_pts, "traj_pts": traj_pts}, f)
'''
        )

    for mode, p_miss_val in [("off", "0.50"), ("on", "0.35")]:
        env = ros_env(port)
        run_d = os.path.join(scratch_dir, f"exp71_{mode}")
        os.makedirs(run_d, exist_ok=True)
        launch_xml = os.path.join(run_d, "exp71.launch")
        with open(launch_xml, "w", encoding="utf-8") as lf_xml:
            lf_xml.write(
                f'''<launch>
  <include file="$(find ego_planner)/launch/run_with_fastlio.launch">
    <arg name="odom_topic" value="/body_odometry"/>
    <arg name="cloud_topic" value="/planning/cloud_registered"/>
    <arg name="frame_id" value="planning_map"/>
    <arg name="goal_height" value="1.0"/>
    <arg name="ground_height" value="-0.5"/>
    <arg name="map_size_x" value="20.0"/>
    <arg name="map_size_y" value="10.0"/>
    <arg name="map_size_z" value="4.0"/>
  </include>
  <param name="/ego_planner_node/grid_map/p_miss" value="{p_miss_val}" type="double"/>
</launch>
'''
            )
        procs = []
        try:
            p_core, lf_core = start_proc(f"roscore -p {port}", env, os.path.join(run_d, "roscore.log"))
            procs.append((p_core, lf_core))
            wait_roscore(env)

            p_ego, lf_ego = start_proc(
                f"roslaunch {launch_xml}",
                env, os.path.join(run_d, "ego.log"),
            )
            procs.append((p_ego, lf_ego))
            time.sleep(3.5)

            out_json = os.path.join(run_d, "result.json")
            run_cmd(f"python3 {helper_py} {out_json}", env, check=True, timeout=45)
            with open(out_json, "r") as f:
                results[mode] = json.load(f)
        finally:
            for p, lf in reversed(procs):
                stop_proc(p, lf)
            time.sleep(1.0)
    return results


# ---------------------------------------------------------------------------
# Sub-test 7.2: Four-way ToF distance-to-speed-limit sweep (real velocity_limiter_node)
# ---------------------------------------------------------------------------
def run_subtest_72(scratch_dir, port=11532):
    helper_py = os.path.join(scratch_dir, "exp72_driver.py")
    with open(helper_py, "w", encoding="utf-8") as f:
        f.write(
            '''#!/usr/bin/env python3
import json, sys, time
import numpy as np
import rospy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Range

out_json = sys.argv[1]
rospy.init_node("exp72_driver")

pubs = {
    d: rospy.Publisher("/tof/" + d, Range, queue_size=5)
    for d in ("front", "rear", "left", "right")
}
vel_pub = rospy.Publisher("/test_velocity", TwistStamped, queue_size=5)

latest_lim = [None]
def on_lim(msg):
    latest_lim[0] = (msg.twist.linear.x, msg.twist.linear.y)

rospy.Subscriber("/tof/limited_velocity", TwistStamped, on_lim, queue_size=5)
rospy.sleep(1.5)

def pub_ranges(vals):
    now = rospy.Time.now()
    for d, r in vals.items():
        m = Range()
        m.header.stamp = now
        m.header.frame_id = "tof_" + d
        m.radiation_type = Range.INFRARED
        m.field_of_view = 0.44
        m.min_range, m.max_range = 0.03, 2.0
        m.range = float(r)
        pubs[d].publish(m)

# Sweep 2.0 m -> 0.1 m for each direction
sweep_dists = np.linspace(2.0, 0.10, 39)
dir_cmds = {
    "front": (0.5, 0.0, 0, +1.0),
    "rear":  (-0.5, 0.0, 0, -1.0),
    "left":  (0.0, 0.5, 1, +1.0),
    "right": (0.0, -0.5, 1, -1.0),
}
data = {}
for d, (vx, vy, axis, sgn) in dir_cmds.items():
    ds, vs = [], []
    for dist in sweep_dists:
        vals = {k: 1.8 for k in ("front", "rear", "left", "right")}
        vals[d] = float(dist)
        for _ in range(4):
            pub_ranges(vals)
            tw = TwistStamped()
            tw.header.stamp = rospy.Time.now()
            tw.header.frame_id = "base_link"
            tw.twist.linear.x, tw.twist.linear.y = vx, vy
            vel_pub.publish(tw)
            rospy.sleep(0.025)
        if latest_lim[0] is not None:
            ds.append(float(dist))
            vs.append(float(sgn * latest_lim[0][axis]))
    data[d] = {"dist_m": ds, "speed_mps": vs}

with open(out_json, "w") as f:
    json.dump(data, f)
'''
        )

    env = ros_env(port)
    run_d = os.path.join(scratch_dir, "exp72_tof")
    os.makedirs(run_d, exist_ok=True)
    procs = []
    try:
        p_core, lf_core = start_proc(f"roscore -p {port}", env, os.path.join(run_d, "roscore.log"))
        procs.append((p_core, lf_core))
        wait_roscore(env)

        p_lim, lf_lim = start_proc(
            "roslaunch tof_velocity_guard velocity_limiter.launch input_type:=twist_stamped "
            "input_topic:=/test_velocity output_topic:=/tof/limited_velocity "
            "stop_distance:=0.35 slow_distance:=0.9 max_horizontal_speed:=0.3 range_timeout:=0.2",
            env, os.path.join(run_d, "limiter.log"),
        )
        procs.append((p_lim, lf_lim))
        time.sleep(2.0)

        out_json = os.path.join(run_d, "result.json")
        run_cmd(f"python3 {helper_py} {out_json}", env, check=True, timeout=45)
        with open(out_json, "r") as f:
            return json.load(f)
    finally:
        for p, lf in reversed(procs):
            stop_proc(p, lf)


# ---------------------------------------------------------------------------
# Sub-test 7.3: Full offline control pipeline + ToF timeout auto-zeroing
# ---------------------------------------------------------------------------
def run_subtest_73(scratch_dir, port=11533):
    env = ros_env(port)
    run_d = os.path.join(scratch_dir, "exp73_ctrl")
    os.makedirs(run_d, exist_ok=True)
    out_bag = os.path.join(run_d, "control.bag")
    procs = []
    try:
        p_core, lf_core = start_proc(f"roscore -p {port}", env, os.path.join(run_d, "roscore.log"))
        procs.append((p_core, lf_core))
        wait_roscore(env)

        p_launch, lf_launch = start_proc(
            "roslaunch test/integration/mid360_reve/replay_ego_control.launch "
            "rviz:=false rate:=1.0 tof_enabled:=true synthetic_tof:=true auto_goal:=true "
            "front_clearance:=1.5 front_obstacle:=0.25 clear_duration:=3.0",
            env, os.path.join(run_d, "replay_ego_control.log"),
        )
        procs.append((p_launch, lf_launch))

        topics = [
            "/position_cmd",
            "/body_odometry",
            "/offline_control/tof/front",
            "/offline_control/tof/rear",
            "/offline_control/tof/left",
            "/offline_control/tof/right",
            "/offline_control/tof_phase",
            "/offline_control/debug",
            "/offline_control/attitude_target",
        ]
        p_rec, lf_rec = start_proc(
            f"rosbag record -O {out_bag} {' '.join(topics)}",
            env, os.path.join(run_d, "record.log"),
        )
        procs.append((p_rec, lf_rec))

        # Wait until synthetic_blocked is observed in replay_ego_control.log (up to 45 s)
        t_start = time.time()
        blocked_wall = None
        while time.time() - t_start < 45.0:
            if os.path.exists(os.path.join(run_d, "replay_ego_control.log")):
                with open(os.path.join(run_d, "replay_ego_control.log"), "r", errors="ignore") as f:
                    txt = f.read()
                if "synthetic_blocked" in txt:
                    blocked_wall = time.time()
                    break
            time.sleep(0.3)

        # Let blocked phase run for 3.0 s
        time.sleep(3.2)

        # Simulate ToF dropout by killing /offline_control/inputs while keeping px4ctrl running for 2.0 s
        # Note: in replay_ego_control.launch inputs has required="true", so killing it would trigger roslaunch shutdown.
        # Instead, let's check if we can pause ToF via SIGSTOP on offline_control_inputs.py!
        # SIGSTOP freezes offline_control_inputs.py (stops publishing ToF -> triggers real range_timeout=0.2s in px4ctrl!)
        # without terminating roslaunch!
        r_pid = run_cmd("pgrep -f offline_control_inputs.py", env, check=False)
        stopped_pids = []
        for line in r_pid.stdout.strip().splitlines():
            if line.strip().isdigit():
                pid = int(line.strip())
                try:
                    os.kill(pid, signal.SIGSTOP)
                    stopped_pids.append(pid)
                except ProcessLookupError:
                    pass
        time.sleep(2.2)

        # Resume before clean shutdown
        for pid in stopped_pids:
            try:
                os.kill(pid, signal.SIGCONT)
            except ProcessLookupError:
                pass

        stop_proc(p_rec, lf_rec, sig=signal.SIGINT, timeout=10.0)
        procs.remove((p_rec, lf_rec))
    finally:
        for p, lf in reversed(procs):
            stop_proc(p, lf)

    return out_bag


def analyze_and_plot_exp07(res71, res72, bag73, lang="zh"):
    os.makedirs(os.path.join(DST, "figures"), exist_ok=True)
    os.makedirs(os.path.join(DST, "data"), exist_ok=True)
    apply_thesis_style(lang=lang)

    # ---------------- 7.1 Analysis & Plot ----------------
    occ_off = np.array(res71["off"]["occ_pts"], dtype=float) if res71["off"]["occ_pts"] else np.zeros((0, 3))
    occ_on = np.array(res71["on"]["occ_pts"], dtype=float) if res71["on"]["occ_pts"] else np.zeros((0, 3))
    traj_off = np.array(res71["off"]["traj_pts"], dtype=float) if res71["off"]["traj_pts"] else np.zeros((0, 3))
    traj_on = np.array(res71["on"]["traj_pts"], dtype=float) if res71["on"]["traj_pts"] else np.zeros((0, 3))

    # Count residual ghost-wall voxels in corridor center (x in [2.5, 3.5], |y| < 1.3)
    def count_ghost(pts):
        if len(pts) == 0:
            return 0
        m = (pts[:, 0] >= 2.5) & (pts[:, 0] <= 3.5) & (np.abs(pts[:, 1]) <= 1.3)
        return int(np.sum(m))

    ghost_off = count_ghost(occ_off)
    ghost_on = count_ghost(occ_on)
    ghost_clear_pct = (1.0 - ghost_on / max(ghost_off, 1)) * 100.0

    fig, axes = plt.subplots(1, 2, figsize=(FIG_FULL_W, 66.0 * MM_TO_IN), facecolor="white")
    for ax, pts, traj, title, gcnt in [
        (axes[0], occ_off, traj_off, f"(a) 关闭射线清除 (通道残留 {ghost_off} 体素)", ghost_off),
        (axes[1], occ_on, traj_on, f"(b) 开启射线清除 (通道残留 {ghost_on} 体素)", ghost_on),
    ]:
        format_axes(ax)
        if len(pts) > 0:
            ax.scatter(pts[:, 0], pts[:, 1], s=4.0, color="#1B3B6F", alpha=0.55, edgecolors="none", label="占据栅格")
        if len(traj) > 0:
            ax.plot(traj[:, 0], traj[:, 1], color="#D94E28", linewidth=1.45, linestyle="--", dashes=(4.0, 1.8), label="EGO 规划轨迹")
        ax.scatter([0.0], [0.0], color="#2E7D5B", s=36, zorder=6, edgecolors="#1A1A1A", linewidths=0.5, label="起点")
        ax.scatter([5.5], [0.0], color="#D94E28", marker="*", s=58, zorder=6, edgecolors="#1A1A1A", linewidths=0.4, label="目标点")
        ax.axvspan(2.6, 3.4, color="#F5D5C8", alpha=0.25)
        ax.set_xlim(-0.8, 7.2)
        ax.set_ylim(-2.3, 2.3)
        ax.set_xlabel("$X$ (m)")
        ax.set_ylabel("$Y$ (m)")
        ax.set_title(title, loc="left", pad=3.5)
    style_legend(axes[0], loc="lower left", ncol=2)
    fig.tight_layout(w_pad=0.8)
    save_thesis_figure(fig, os.path.join(DST, "figures/01_ray_clearing_comparison"))
    plt.close(fig)

    # ---------------- 7.2 Analysis & Plot ----------------
    d_stop, d_slow, v_max = 0.35, 0.90, 0.30
    def theory_speed(d):
        c = np.clip((d - d_stop) / (d_slow - d_stop), 0.0, 1.0)
        return v_max * c

    dir_devs = {}
    fig, ax = plt.subplots(1, 1, figsize=(FIG_FULL_W, 70.0 * MM_TO_IN), facecolor="white")
    format_axes(ax)
    d_grid = np.linspace(0.05, 2.05, 250)
    ax.plot(d_grid, theory_speed(d_grid), **THESIS_STYLE["reference"], label="理论分段限幅曲线")
    styles_4 = {
        "front": ("#D94E28", "o", "前向 ToF"),
        "rear":  ("#1B3B6F", "s", "后向 ToF"),
        "left":  ("#2E7D5B", "^", "左向 ToF"),
        "right": ("#8E44AD", "D", "右向 ToF"),
    }
    for dname, (col, mk, lbl) in styles_4.items():
        ds = np.array(res72[dname]["dist_m"], dtype=float)
        vs = np.array(res72[dname]["speed_mps"], dtype=float)
        dev = float(np.max(np.abs(vs - theory_speed(ds)))) if len(ds) else float("nan")
        dir_devs[dname] = dev
        ax.scatter(ds, vs, color=col, marker=mk, s=16, alpha=0.75, edgecolors="none", label=f"{lbl} (最大偏 {dev:.4f} m/s)")
    ax.axvline(d_stop, color="#D94E28", linestyle=":", linewidth=0.9, label=f"禁行区 $d_{{stop}}={d_stop}$ m")
    ax.axvline(d_slow, color="#1B3B6F", linestyle=":", linewidth=0.9, label=f"减速区 $d_{{slow}}={d_slow}$ m")
    ax.set_xlabel("ToF 测距距离 (m)")
    ax.set_ylabel("允许水平速度上限 (m/s)")
    ax.set_xlim(0.05, 2.05)
    ax.set_ylim(-0.02, 0.35)
    style_legend(ax, loc="lower right", ncol=2)
    fig.tight_layout()
    save_thesis_figure(fig, os.path.join(DST, "figures/02_tof_distance_speed_limit"))
    plt.close(fig)

    # ---------------- 7.3 Analysis & Plot ----------------
    tof_t = {d: [] for d in ("front", "rear", "left", "right")}
    tof_r = {d: [] for d in ("front", "rear", "left", "right")}
    cmd_t, cmd_vx, cmd_vy = [], [], []
    odom_t, odom_yaw = [], []
    dbg_t, dbg_vx, dbg_vy, dbg_ax, dbg_ay, dbg_roll, dbg_pitch, dbg_thr = [], [], [], [], [], [], [], []
    att_t, att_roll, att_pitch, att_thr = [], [], [], []

    with rosbag.Bag(bag73, "r") as bag:
        for topic, msg, bag_t in bag.read_messages():
            ts = msg.header.stamp.to_sec() if hasattr(msg, "header") and not msg.header.stamp.is_zero() else bag_t.to_sec()
            if topic.startswith("/offline_control/tof/"):
                dname = topic.split("/")[-1]
                if dname in tof_t:
                    tof_t[dname].append(ts)
                    tof_r[dname].append(float(msg.range))
            elif topic == "/body_odometry":
                odom_t.append(ts)
                q = msg.pose.pose.orientation
                _, _, y = quat_to_rpy_deg(q.x, q.y, q.z, q.w)
                odom_yaw.append(math.radians(y))
            elif topic == "/position_cmd":
                cmd_t.append(ts)
                cmd_vx.append(float(msg.velocity.x))
                cmd_vy.append(float(msg.velocity.y))
            elif topic == "/offline_control/debug":
                dbg_t.append(ts)
                dbg_vx.append(float(msg.des_v_x))
                dbg_vy.append(float(msg.des_v_y))
                dbg_ax.append(float(msg.des_a_x))
                dbg_ay.append(float(msg.des_a_y))
                r, p, _ = quat_to_rpy_deg(msg.des_q_x, msg.des_q_y, msg.des_q_z, msg.des_q_w)
                dbg_roll.append(r)
                dbg_pitch.append(p)
                dbg_thr.append(float(msg.des_thr))
            elif topic == "/offline_control/attitude_target":
                att_t.append(ts)
                q = msg.orientation
                r, p, _ = quat_to_rpy_deg(q.x, q.y, q.z, q.w)
                att_roll.append(r)
                att_pitch.append(p)
                att_thr.append(float(msg.thrust))

    t0 = min([arr[0] for arr in [dbg_t, cmd_t, tof_t["front"]] if len(arr) > 0])
    for d in tof_t:
        tof_t[d] = np.array(tof_t[d], dtype=float) - t0
        tof_r[d] = np.array(tof_r[d], dtype=float)
    odom_t = np.array(odom_t, dtype=float) - t0
    odom_yaw = np.unwrap(np.array(odom_yaw, dtype=float)) if len(odom_yaw) else np.array([])
    cmd_t = np.array(cmd_t, dtype=float) - t0
    cmd_vx_arr, cmd_vy_arr = np.array(cmd_vx, dtype=float), np.array(cmd_vy, dtype=float)
    cmd_spd = np.hypot(cmd_vx_arr, cmd_vy_arr) if len(cmd_t) else np.array([])
    dbg_t = np.array(dbg_t, dtype=float) - t0
    dbg_vx_arr, dbg_vy_arr = np.array(dbg_vx, dtype=float), np.array(dbg_vy, dtype=float)
    dbg_spd = np.hypot(dbg_vx_arr, dbg_vy_arr) if len(dbg_t) else np.array([])
    dbg_acc = np.hypot(np.array(dbg_ax), np.array(dbg_ay)) if len(dbg_t) else np.array([])
    dbg_roll = np.array(dbg_roll, dtype=float)
    dbg_pitch = np.array(dbg_pitch, dtype=float)
    dbg_thr = np.array(dbg_thr, dtype=float)

    # Project desired velocity onto body forward axis (front ToF direction)
    if len(odom_t) > 1 and len(dbg_t) > 0:
        yaw_dbg = np.interp(dbg_t, odom_t, odom_yaw)
        dbg_v_fwd = np.cos(yaw_dbg) * dbg_vx_arr + np.sin(yaw_dbg) * dbg_vy_arr
    else:
        dbg_v_fwd = dbg_spd
    if len(odom_t) > 1 and len(cmd_t) > 0:
        yaw_cmd = np.interp(cmd_t, odom_t, odom_yaw)
        cmd_v_fwd = np.cos(yaw_cmd) * cmd_vx_arr + np.sin(yaw_cmd) * cmd_vy_arr
    else:
        cmd_v_fwd = cmd_spd

    # Identify blocked start time & timeout start time
    tf_arr, rf_arr = tof_t["front"], tof_r["front"]
    blk_idx = np.where(rf_arr < 0.35)[0]
    t_blk_start = float(tf_arr[blk_idx[0]]) if len(blk_idx) > 0 else None
    t_tof_last = float(tf_arr[-1]) if len(tf_arr) > 0 else None
    t_timeout_end = float(dbg_t[-1]) if len(dbg_t) > 0 else None

    # Measure near-obstacle response latency (ms): from t_blk_start to forward velocity dbg_v_fwd <= 0.01 m/s
    near_obs_latency_ms = None
    if t_blk_start is not None and len(dbg_t) > 0:
        after_blk = np.where((dbg_t >= t_blk_start) & (dbg_v_fwd <= 0.01))[0]
        if len(after_blk) > 0:
            near_obs_latency_ms = float((dbg_t[after_blk[0]] - t_blk_start) * 1000.0)

    # Measure timeout auto-zeroing latency (ms): after last ToF msg, check when dbg_spd <= 0.01 m/s
    timeout_zero_ms = None
    if t_tof_last is not None and len(dbg_t) > 0:
        after_to = np.where((dbg_t >= t_tof_last + 0.18) & (dbg_spd <= 0.01))[0]
        if len(after_to) > 0:
            timeout_zero_ms = float((dbg_t[after_to[0]] - t_tof_last) * 1000.0)

    # Window around command + blocked + timeout for crisp visualization
    t_win_lo = max(0.0, (float(cmd_t[0]) - 1.0) if len(cmd_t) > 0 else 0.0)
    t_win_hi = float(dbg_t[-1]) if len(dbg_t) > 0 else 10.0

    fig, axes = plt.subplots(4, 1, figsize=(FIG_FULL_W, 148.0 * MM_TO_IN), sharex=True, facecolor="white")

    def shade_zones(ax):
        if t_blk_start is not None and t_tof_last is not None:
            ax.axvspan(t_blk_start, t_tof_last, color="#F5D5C8", alpha=0.35, label="近障限幅区" if ax is axes[0] else None)
        if t_tof_last is not None and t_timeout_end is not None and t_timeout_end > t_tof_last + 0.25:
            ax.axvspan(t_tof_last + 0.2, t_timeout_end, color="#CBD6E6", alpha=0.40, label="超时归零保护区" if ax is axes[0] else None)

    # Panel 1: 4-way ToF distance
    format_axes(axes[0])
    shade_zones(axes[0])
    axes[0].plot(tof_t["front"], tof_r["front"], color="#D94E28", linewidth=1.15, label="前向 ToF")
    axes[0].plot(tof_t["rear"], tof_r["rear"], color="#1B3B6F", linestyle="--", linewidth=0.9, label="后/左/右 ToF")
    axes[0].axhline(0.35, color="#1A1A1A", linestyle=":", linewidth=0.85, label="禁行门限 0.35 m")
    axes[0].set_ylabel("ToF 距离 (m)")
    axes[0].set_title("(a) 四向 ToF 测距输入", loc="left", pad=3.0)
    style_legend(axes[0], loc="lower left", ncol=3)

    # Panel 2: EGO raw desired velocity vs ToF-limited velocity (forward & norm)
    format_axes(axes[1])
    shade_zones(axes[1])
    if len(cmd_t) > 0:
        axes[1].plot(cmd_t, cmd_v_fwd, **THESIS_STYLE["fastlio2"], label="EGO 原始前向期望速度")
    if len(dbg_t) > 0:
        axes[1].plot(dbg_t, dbg_v_fwd, **THESIS_STYLE["proposed"], label="ToF 限幅后前向速度")
        axes[1].plot(dbg_t, dbg_spd, color="#2E7D5B", linestyle="-.", linewidth=0.85, label="限幅后水平合速度")
    axes[1].axhline(0.0, color="#555555", linewidth=0.6)
    axes[1].set_ylabel("速度 (m/s)")
    axes[1].set_title("(b) 原始期望速度与 ToF 安全限幅速度对比", loc="left", pad=3.0)
    style_legend(axes[1], loc="lower left", ncol=3)

    # Panel 3: Limited acceleration
    format_axes(axes[2])
    shade_zones(axes[2])
    if len(dbg_t) > 0:
        axes[2].plot(dbg_t, dbg_acc, color="#2E7D5B", linewidth=1.05, label="限幅后水平加速度模长")
    axes[2].axhline(0.6, color="#1A1A1A", linestyle=":", linewidth=0.85, label="加速度上限 0.6 m/s²")
    axes[2].set_ylabel("加速度 (m/s²)")
    axes[2].set_title("(c) ToF 约束后水平加速度输出", loc="left", pad=3.0)
    style_legend(axes[2], loc="upper right", ncol=2)

    # Panel 4: px4ctrl desired Roll/Pitch & Thrust
    format_axes(axes[3])
    shade_zones(axes[3])
    if len(dbg_t) > 0:
        axes[3].plot(dbg_t, dbg_roll, color="#1B3B6F", linewidth=0.95, label="期望 Roll (°)")
        axes[3].plot(dbg_t, dbg_pitch, color="#D94E28", linestyle="--", linewidth=1.0, dashes=(4.0, 1.8), label="期望 Pitch (°)")
    axes[3].set_ylabel("期望姿态角 (°)")
    axes[3].set_xlabel("时间 (s)")
    axes[3].set_title("(d) px4ctrl 期望姿态角与归一化推力输出", loc="left", pad=3.0)
    ax3_r = axes[3].twinx()
    if len(dbg_t) > 0:
        ax3_r.plot(dbg_t, dbg_thr, color="#1A1A1A", linestyle="-.", linewidth=0.95, label="归一化推力")
    ax3_r.set_ylabel("归一化推力")
    ax3_r.set_ylim(0.0, 1.0)
    h1, l1 = axes[3].get_legend_handles_labels()
    h2, l2 = ax3_r.get_legend_handles_labels()
    axes[3].legend(h1 + h2, l1 + l2, loc="upper right", ncol=3, frameon=True, fancybox=False, fontsize=6.8)
    axes[3].set_xlim(t_win_lo, t_win_hi)

    fig.tight_layout(h_pad=0.6)
    save_thesis_figure(fig, os.path.join(DST, "figures/03_control_pipeline_sync"))
    plt.close(fig)

    # Save lossless NPZ & CSV
    np.savez_compressed(
        os.path.join(DST, "data/raw_data.npz"),
        occ_off=occ_off, occ_on=occ_on, traj_off=traj_off, traj_on=traj_on,
        tof_front_t=tof_t["front"], tof_front_r=tof_r["front"],
        cmd_t=cmd_t, cmd_spd=cmd_spd,
        dbg_t=dbg_t, dbg_spd=dbg_spd, dbg_acc=dbg_acc,
        dbg_roll=dbg_roll, dbg_pitch=dbg_pitch, dbg_thr=dbg_thr,
    )
    with open(os.path.join(DST, "data/control_sync_per_frame.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_rel_s", "des_v_norm_mps", "des_a_norm_mps2", "des_roll_deg", "des_pitch_deg", "des_thrust"])
        for i in range(len(dbg_t)):
            w.writerow([f"{dbg_t[i]:.6f}", f"{dbg_spd[i]:.4f}", f"{dbg_acc[i]:.4f}",
                        f"{dbg_roll[i]:.3f}", f"{dbg_pitch[i]:.3f}", f"{dbg_thr[i]:.4f}"])

    metrics = {
        "experiment": "exp07_planning_tof_control",
        "subtest_71_ray_clearing": {
            "total_occ_voxels_off": int(len(occ_off)),
            "total_occ_voxels_on": int(len(occ_on)),
            "corridor_ghost_voxels_off": ghost_off,
            "corridor_ghost_voxels_on": ghost_on,
            "ghost_voxel_clear_rate_pct": ghost_clear_pct,
            "traj_points_off": int(len(traj_off)),
            "traj_points_on": int(len(traj_on)),
        },
        "subtest_72_tof_sweep": {
            "note": "No physical ToF serial board attached; drove real tof_velocity_guard/velocity_limiter_node with synthetic continuous 2.0->0.1 m approach sweep.",
            "stop_distance_m": d_stop,
            "slow_distance_m": d_slow,
            "max_horizontal_speed_mps": v_max,
            "max_deviation_mps_by_dir": dir_devs,
            "overall_max_deviation_mps": float(max(dir_devs.values())),
        },
        "subtest_73_offline_control_pipeline": {
            "launch": "test/integration/mid360_reve/replay_ego_control.launch",
            "n_position_cmd": int(len(cmd_t)),
            "n_debug_frames": int(len(dbg_t)),
            "n_attitude_target_frames": int(len(att_t)),
            "blocked_start_t_s": t_blk_start,
            "tof_dropout_t_s": t_tof_last,
            "near_obstacle_response_latency_ms": near_obs_latency_ms,
            "timeout_auto_zero_response_ms": timeout_zero_ms,
            "peak_ego_raw_speed_mps": float(np.max(cmd_spd)) if len(cmd_spd) else None,
            "peak_limited_speed_mps": float(np.max(dbg_spd)) if len(dbg_spd) else None,
            "peak_limited_accel_mps2": float(np.max(dbg_acc)) if len(dbg_acc) else None,
        },
    }
    with open(os.path.join(DST, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump(metrics, f, indent=2, ensure_ascii=False)

    lat_obs_str = f"{near_obs_latency_ms:.1f} ms" if near_obs_latency_ms is not None else "—"
    lat_to_str = f"{timeout_zero_ms:.1f} ms" if timeout_zero_ms is not None else "—"
    lines = [
        "# 实验 7：局部规划与四向 ToF 安全控制离线联调（对应论文 6.3）",
        "",
        "## 核心指标汇总表（可直接填入论文三线表）",
        "",
        "| 子测试项 | 指标 | 实测结果 |",
        "| :--- | :--- | :---: |",
        f"| **7.1 折返射线清除防“假墙”** | 通道假墙区域残留体素数（关闭 vs 开启） | {ghost_off} → **{ghost_on}** (清除率 **{ghost_clear_pct:.1f}%**) |",
        f"| **7.2 四向 ToF 限幅特性**（合成连续逼近驱动真实 `velocity_limiter_node`） | 四向实测与理论分段曲线最大偏差 | **{max(dir_devs.values()):.4f} m/s** |",
        f"| **7.3 全链路离线控制联调**（`replay_ego_control.launch`） | 收到规划指令 / 控制调试 / 姿态目标帧数 | {len(cmd_t)} / {len(dbg_t)} / {len(att_t)} |",
        f"| **7.3 近障安全响应** | 前向 ToF 跌至 `0.25 m` 后限幅响应延迟 | **{lat_obs_str}** |",
        f"| **7.3 失效保护响应** | 模拟 ToF 断流后超时自动归零响应时间（`range_timeout=0.2 s`） | **{lat_to_str}** |",
        "",
        "> 注：本机当前无实体 ToF 串口硬件接入，子测试 7.2 与 7.3 均采用合成连续/阶跃 ToF 测距序列驱动真实的 `tof_velocity_guard` 与 `px4ctrl_node` 控制链路完成闭环验证，未伪造任何硬件实测数据。",
        "",
        "## 复现命令",
        "```bash",
        "python3 test/integration/mid360_reve/scripts/run_exp07.py --lang zh",
        "```",
    ]
    with open(os.path.join(DST, "SUMMARY.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"[Exp 07] Done -> ghost {ghost_off}->{ghost_on}, tof_max_dev={max(dir_devs.values()):.4f} m/s, obs_lat={lat_obs_str}, to_lat={lat_to_str}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lang", choices=["zh", "en"], default="zh")
    ap.add_argument("--scratch-dir", default=os.path.join(REPO_ROOT, "logs", "thesis-experiments-antigravity", "exp07"))
    ap.add_argument("--reuse-71-72", action="store_true")
    ap.add_argument("--reuse-72-73", action="store_true")
    args = ap.parse_args()
    os.makedirs(args.scratch_dir, exist_ok=True)
    if args.reuse_71_72 and os.path.exists(os.path.join(args.scratch_dir, "exp71_on/result.json")):
        with open(os.path.join(args.scratch_dir, "exp71_off/result.json")) as f:
            r_off = json.load(f)
        with open(os.path.join(args.scratch_dir, "exp71_on/result.json")) as f:
            r_on = json.load(f)
        res71 = {"off": r_off, "on": r_on}
        with open(os.path.join(args.scratch_dir, "exp72_tof/result.json")) as f:
            res72 = json.load(f)
        bag73 = run_subtest_73(args.scratch_dir, port=11533)
    elif args.reuse_72_73 and os.path.exists(os.path.join(args.scratch_dir, "exp73_ctrl/control.bag")):
        res71 = run_subtest_71(args.scratch_dir, port=11531)
        with open(os.path.join(args.scratch_dir, "exp72_tof/result.json")) as f:
            res72 = json.load(f)
        bag73 = os.path.join(args.scratch_dir, "exp73_ctrl/control.bag")
    else:
        res71 = run_subtest_71(args.scratch_dir, port=11531)
        res72 = run_subtest_72(args.scratch_dir, port=11532)
        bag73 = run_subtest_73(args.scratch_dir, port=11533)
    analyze_and_plot_exp07(res71, res72, bag73, lang=args.lang)


if __name__ == "__main__":
    main()
