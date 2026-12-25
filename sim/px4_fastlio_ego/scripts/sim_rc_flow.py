#!/usr/bin/env python3
"""
Simulate full real-flight SOP in PX4 SITL + Gazebo + FAST-LIO2 + EGO-Planner + px4ctrl,
including virtual RC switches matching src/px4ctrl/src/input.cpp:
  - CH5 (channels[4]): <1750 = MANUAL_CTRL, >1750 = AUTO_HOVER (requests OFFBOARD)
  - CH6 (channels[5]): <1750 = stay hover,  >1750 = CMD_CTRL (tracks EGO /planning/pos_cmd)

Usage:
  Auto full-SOP test:
    python3 sim_rc_flow.py --auto
  Interactive keyboard RC teleop:
    python3 sim_rc_flow.py --manual
"""
import argparse
import math
import sys
import threading
import time

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ParamValue, RCIn, State, StatusText
from mavros_msgs.srv import CommandBool, CommandTOL, ParamSet, SetMode
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand


class VirtualRcSop:
    def __init__(self):
        self.state = State()
        self.px4_pose = None
        self.lio_pose = None
        self.cmd_count = 0
        self.lock = threading.Lock()
        # 8-channel RC: roll, pitch, throttle, yaw, mode(CH5), gear(CH6), aux1, aux2
        self.channels = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000]
        self.streaming_rc = True
        self.streaming_sp = False
        self.sp_target = (0.0, 0.0, 1.4, 0.0)

        self.pub_rc = rospy.Publisher("/mavros/rc/in", RCIn, queue_size=10)
        self.pub_sp = rospy.Publisher("/mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.pub_goal = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=2)

        rospy.Subscriber("/mavros/state", State, self._cb_state, queue_size=5)
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self._cb_px4, queue_size=10)
        rospy.Subscriber("/body_odometry", Odometry, self._cb_lio, queue_size=10)
        rospy.Subscriber("/planning/pos_cmd", PositionCommand, self._cb_cmd, queue_size=10)
        rospy.Subscriber("/mavros/statustext/recv", StatusText,
                         lambda m: print(f"  [PX4] {m.text}", flush=True), queue_size=10)

        rospy.wait_for_service("/mavros/cmd/arming", timeout=20.0)
        rospy.wait_for_service("/mavros/cmd/takeoff", timeout=20.0)
        rospy.wait_for_service("/mavros/set_mode", timeout=20.0)
        rospy.wait_for_service("/mavros/param/set", timeout=20.0)
        self.srv_arm = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.srv_takeoff = rospy.ServiceProxy("/mavros/cmd/takeoff", CommandTOL)
        self.srv_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.srv_param = rospy.ServiceProxy("/mavros/param/set", ParamSet)

        self._rc_thread = threading.Thread(target=self._rc_loop, daemon=True)
        self._sp_thread = threading.Thread(target=self._sp_loop, daemon=True)
        self._rc_thread.start()
        self._sp_thread.start()

    def _cb_state(self, m):
        self.state = m

    def _cb_px4(self, m):
        self.px4_pose = m.pose

    def _cb_lio(self, m):
        self.lio_pose = m.pose.pose

    def _cb_cmd(self, m):
        self.cmd_count += 1

    def _rc_loop(self):
        seq = 0
        while not rospy.is_shutdown() and self.streaming_rc:
            msg = RCIn()
            msg.header.stamp = rospy.Time.now()
            msg.header.seq = seq
            msg.rssi = 100
            with self.lock:
                msg.channels = list(self.channels)
            self.pub_rc.publish(msg)
            seq += 1
            time.sleep(0.05)  # 20 Hz RC frames

    def _sp_loop(self):
        while not rospy.is_shutdown():
            if self.streaming_sp:
                x, y, z, yaw = self.sp_target
                ps = PoseStamped()
                ps.header.stamp = rospy.Time.now()
                ps.header.frame_id = "map"
                ps.pose.position.x = x
                ps.pose.position.y = y
                ps.pose.position.z = z
                ps.pose.orientation.z = math.sin(0.5 * yaw)
                ps.pose.orientation.w = math.cos(0.5 * yaw)
                self.pub_sp.publish(ps)
            time.sleep(0.05)

    def set_switches(self, ch5, ch6, throttle=None):
        with self.lock:
            self.channels[4] = int(ch5)
            self.channels[5] = int(ch6)
            if throttle is not None:
                self.channels[2] = int(throttle)
        print(f"  [RC] CH5(mode)={ch5}, CH6(cmd)={ch6}, THR={self.channels[2]}", flush=True)

    def send_goal(self, x=10.0, y=0.0, z=1.5):
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = "planning_map"
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.position.z = z
        goal.pose.orientation.w = 1.0
        self.pub_goal.publish(goal)
        print(f"  [GOAL] Published ({x:.1f}, {y:.1f}, {z:.1f}) in planning_map", flush=True)

    def wait_ready(self, timeout=30.0):
        t0 = time.time()
        while not rospy.is_shutdown() and (not self.state.connected or self.px4_pose is None or self.lio_pose is None):
            if time.time() - t0 > timeout:
                print("[FAIL] Timeout waiting for MAVROS / /body_odometry", flush=True)
                return False
            time.sleep(0.1)
        for pname, pval in [("COM_RCL_EXCEPT", 4), ("NAV_DLL_ACT", 0), ("NAV_RCL_ACT", 0), ("COM_RC_IN_MODE", 1)]:
            try:
                self.srv_param(pname, ParamValue(integer=pval, real=0.0))
            except Exception:
                pass
        print(f"[STEP 1] Ready! PX4 mode={self.state.mode}, /body_odometry online.", flush=True)
        return True

    def manual_takeoff_hover(self, target_z=1.3, timeout=30.0):
        print(f"[STEP 2] Simulating manual arm & takeoff hover via AUTO.TAKEOFF (CH5=1000, CH6=1000)...", flush=True)
        self.set_switches(1000, 1000, throttle=1500)
        self.streaming_sp = False
        self.srv_param("MIS_TAKEOFF_ALT", ParamValue(integer=0, real=float(target_z)))
        t0 = time.time()
        last_req = 0.0
        while not rospy.is_shutdown() and time.time() - t0 < timeout:
            if time.time() - last_req > 2.0:
                if not self.state.armed:
                    r = self.srv_arm(True)
                    print(f"  [REQ] ARM -> success={r.success}, result={r.result}", flush=True)
                elif self.state.mode == "AUTO.LOITER" and self.px4_pose.position.z < 0.3:
                    r = self.srv_mode(custom_mode="AUTO.TAKEOFF")
                    print(f"  [REQ] AUTO.TAKEOFF -> mode_sent={r.mode_sent}, cur={self.state.mode}", flush=True)
                last_req = time.time()
            if self.state.armed and self.px4_pose.position.z > 0.45 and self.lio_pose.position.z > 0.45 and time.time() - t0 > 6.0:
                print(f"[PASS] Airborne hover in {self.state.mode}! PX4=({self.px4_pose.position.x:.2f}, {self.px4_pose.position.y:.2f}, {self.px4_pose.position.z:.2f}) m, "
                      f"LIO=({self.lio_pose.position.x:.2f}, {self.lio_pose.position.y:.2f}, {self.lio_pose.position.z:.2f}) m", flush=True)
                return True
            time.sleep(0.1)
        print(f"[FAIL] Takeoff timeout! mode={self.state.mode}, armed={self.state.armed}, z={self.px4_pose.position.z:.2f}", flush=True)
        return False

    def switch_to_px4ctrl_hover(self):
        print("[STEP 3] Flipping RC CH5: 1000 -> 2000 (px4ctrl AUTO_HOVER takeover)...", flush=True)
        self.streaming_sp = False  # hand control fully to px4ctrl
        self.set_switches(2000, 1000, throttle=1500)
        time.sleep(2.5)
        p = self.px4_pose.position
        print(f"  [STATUS] mode={self.state.mode}, armed={self.state.armed}, PX4=({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) m", flush=True)

    def switch_to_ego_cmd(self, gx=10.0, gy=0.0, gz=1.5, max_time=28.0):
        print("[STEP 4] Flipping RC CH6: 1000 -> 2000 (px4ctrl CMD_CTRL) + sending EGO goal...", flush=True)
        self.set_switches(2000, 2000, throttle=1500)
        time.sleep(0.3)
        self.send_goal(gx, gy, gz)

        pillars = [(4.0, 0.5, 0.45), (7.5, -1.8, 0.55), (9.0, 2.2, 0.50), (13.0, -0.4, 0.65)]
        min_clr = 99.0
        t0 = time.time()
        last_log = 0.0
        reached = False
        while not rospy.is_shutdown() and time.time() - t0 < max_time:
            px, py, pz = self.px4_pose.position.x, self.px4_pose.position.y, self.px4_pose.position.z
            lx, ly, lz = self.lio_pose.position.x, self.lio_pose.position.y, self.lio_pose.position.z
            for ox, oy, r in pillars:
                min_clr = min(min_clr, math.hypot(px - ox, py - oy) - r)
            if time.time() - last_log >= 2.0:
                print(f"  t={time.time()-t0:4.1f}s | mode={self.state.mode} | PX4=({px:5.2f},{py:5.2f},{pz:4.2f}) | "
                      f"LIO=({lx:5.2f},{ly:5.2f},{lz:4.2f}) | cmds={self.cmd_count} | min_clr={min_clr:.2f}m", flush=True)
                last_log = time.time()
            if math.hypot(px - gx, py - gy) < 1.0 and time.time() - t0 > 4.0:
                reached = True
                print(f"[PASS] Goal ({gx:.1f}, {gy:.1f}) reached in {time.time()-t0:.1f}s!", flush=True)
                break
            time.sleep(0.05)
        return reached, min_clr

    def handback_and_land(self, timeout=20.0):
        print("[STEP 5] Flipping RC CH6/CH5: 2000 -> 1000 (return to MANUAL) & AUTO.LAND...", flush=True)
        self.set_switches(1000, 1000, throttle=1000)
        self.streaming_sp = False
        self.srv_mode(custom_mode="AUTO.LAND")
        t0 = time.time()
        while not rospy.is_shutdown() and time.time() - t0 < timeout:
            if not self.state.armed or self.px4_pose.position.z < 0.25:
                print(f"[PASS] Landed! mode={self.state.mode}, armed={self.state.armed}, z={self.px4_pose.position.z:.2f} m", flush=True)
                return True
            time.sleep(0.2)
        print(f"[WARN] Landing still in progress: z={self.px4_pose.position.z:.2f} m", flush=True)
        return False

    def run_auto(self):
        if not self.wait_ready():
            return False
        if not self.manual_takeoff_hover():
            return False
        self.switch_to_px4ctrl_hover()
        reached, min_clr = self.switch_to_ego_cmd()
        landed = self.handback_and_land()
        print("\n=== FULL RC + px4ctrl SOP SUMMARY ===", flush=True)
        print(f"  Goal reached: {reached}", flush=True)
        print(f"  Min obstacle clearance: {min_clr:.2f} m", flush=True)
        print(f"  EGO pos_cmd received: {self.cmd_count}", flush=True)
        print(f"  Landed safely: {landed}", flush=True)
        self.streaming_rc = False
        return min_clr > 0.15 and self.cmd_count > 10

    def run_manual(self):
        if not self.wait_ready():
            return False
        print("\n=== INTERACTIVE VIRTUAL RC TELEOP ===", flush=True)
        print("  t : Arm & takeoff hover (1.4 m)")
        print("  1 : RC CH5=1000, CH6=1000 (MANUAL_CTRL)")
        print("  2 : RC CH5=2000, CH6=1000 (px4ctrl AUTO_HOVER)")
        print("  3 : RC CH5=2000, CH6=2000 (px4ctrl CMD_CTRL)")
        print("  g : Send EGO goal (10.0, 0.0, 1.5)")
        print("  l : Return switches to MANUAL & AUTO.LAND")
        print("  q : Quit\n", flush=True)
        while not rospy.is_shutdown():
            try:
                cmd = input("rc> ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                break
            if cmd == "t":
                self.manual_takeoff_hover()
            elif cmd == "1":
                self.streaming_sp = False
                self.set_switches(1000, 1000, throttle=1500)
            elif cmd == "2":
                self.streaming_sp = False
                self.set_switches(2000, 1000, throttle=1500)
            elif cmd == "3":
                self.streaming_sp = False
                self.set_switches(2000, 2000, throttle=1500)
            elif cmd == "g":
                self.send_goal(10.0, 0.0, 1.5)
            elif cmd == "l":
                self.handback_and_land()
            elif cmd == "q":
                break
        self.streaming_rc = False
        return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--auto", action="store_true", help="Run full automated RC+px4ctrl SOP demo")
    parser.add_argument("--manual", action="store_true", help="Interactive keyboard virtual RC")
    args = parser.parse_args()
    rospy.init_node("sim_rc_flow")
    sop = VirtualRcSop()
    ok = sop.run_manual() if args.manual and not args.auto else sop.run_auto()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
