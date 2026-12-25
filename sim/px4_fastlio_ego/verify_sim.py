#!/usr/bin/env python3
"""Automated end-to-end verification of PX4 SITL + Gazebo + MAVROS + FAST-LIO2 + EGO-Planner."""
import os
import signal
import subprocess
import time

env = os.environ.copy()
env["ROS_MASTER_URI"] = "http://127.0.0.1:11721"
env["ROS_IP"] = "127.0.0.1"

log_f = open("/tmp/sim_verify.log", "w")
p = subprocess.Popen(
    ["bash", "/home/ym/Desktop/lhy/MyWorks/sim/px4_fastlio_ego/run_sim.sh", "-p", "11721", "gui:=false", "rviz:=false"],
    env=env, stdout=log_f, stderr=subprocess.STDOUT, preexec_fn=os.setsid
)

print("Waiting 22s for PX4 SITL + Gazebo + MAVROS + FAST-LIO2 + EGO-Planner to boot...", flush=True)
time.sleep(22.0)

setup = "source /opt/ros/noetic/setup.bash && source /home/ym/Desktop/lhy/MyWorks/devel/setup.bash"
check_py = """
import rospy
from mavros_msgs.msg import State
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

rospy.init_node("sim_verifier")

def chk(topic, cls, name):
    try:
        m = rospy.wait_for_message(topic, cls, timeout=6.0)
        extra = ""
        if name == "MAVROS_STATE":
            extra = "connected=%s, mode=%s" % (m.connected, m.mode)
        elif name == "LIVOX_LIDAR":
            extra = "points=%d" % m.point_num
        elif name == "FASTLIO_ODOM":
            pos = m.pose.pose.position
            extra = "pos=(%.3f, %.3f, %.3f)" % (pos.x, pos.y, pos.z)
        print("[PASS] %-14s (%s): %s" % (name, topic, extra))
    except Exception as e:
        print("[FAIL] %-14s (%s): %s" % (name, topic, e))

chk("/mavros/state", State, "MAVROS_STATE")
chk("/livox/imu", Imu, "LIVOX_IMU")
chk("/livox/lidar", CustomMsg, "LIVOX_LIDAR")
chk("/Odometry", Odometry, "FASTLIO_ODOM")
chk("/mavros/vision_pose/pose", PoseStamped, "VISION_POSE")
"""

try:
    res = subprocess.run(["bash", "-c", f"{setup} && python3 -c '{check_py}'"], env=env, capture_output=True, text=True)
    print(res.stdout)
    if res.stderr:
        print("STDERR:", res.stderr[-400:])
finally:
    for sig in [signal.SIGINT, signal.SIGKILL]:
        try:
            os.killpg(os.getpgid(p.pid), sig)
            p.wait(timeout=10)
            break
        except Exception:
            pass
    log_f.close()
