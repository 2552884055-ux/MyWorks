#!/usr/bin/env python3
"""
Full closed-loop autonomous flight test in PX4 SITL + Gazebo + FAST-LIO2 + EGO-Planner:
  1. Stream setpoints -> switch to OFFBOARD -> ARM -> Takeoff to (0, 0, 1.5 m)
  2. Send 2D Nav Goal (10.0, 0.0, 1.5 m) to EGO-Planner (past obstacle pillars!)
  3. Track /planning/pos_cmd via /mavros/setpoint_raw/local
  4. Verify collision-free obstacle avoidance, FAST-LIO2 vs PX4 tracking, and goal arrival!
"""
import math
import threading
import time
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ParamValue, PositionTarget, State, StatusText
from mavros_msgs.srv import CommandBool, ParamSet, SetMode
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand


class EgoSitlFlyer:
    def __init__(self):
        self.state = State()
        self.px4_pose = None
        self.lio_pose = None
        self.pos_cmd = None
        self.pos_cmd_count = 0
        self.target = (0.0, 0.0, 1.5, 0.0)
        self.streaming = False

        self.pub_sp = rospy.Publisher("/mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.pub_goal = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=2)

        rospy.Subscriber("/mavros/state", State, self.cb_state, queue_size=5)
        rospy.Subscriber("/mavros/statustext/recv", StatusText, lambda m: print(f"  [PX4] {m.text}", flush=True), queue_size=10)
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self.cb_px4, queue_size=10)
        rospy.Subscriber("/body_odometry", Odometry, self.cb_lio, queue_size=10)
        rospy.Subscriber("/planning/pos_cmd", PositionCommand, self.cb_cmd, queue_size=10)

        rospy.wait_for_service("/mavros/cmd/arming", timeout=20.0)
        rospy.wait_for_service("/mavros/set_mode", timeout=20.0)
        rospy.wait_for_service("/mavros/param/set", timeout=20.0)
        self.srv_arm = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.srv_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.srv_param = rospy.ServiceProxy("/mavros/param/set", ParamSet)

    def cb_state(self, m):
        self.state = m

    def cb_px4(self, m):
        self.px4_pose = m.pose

    def cb_lio(self, m):
        self.lio_pose = m.pose.pose

    def cb_cmd(self, m):
        self.pos_cmd = m
        self.pos_cmd_count += 1

    def send_pos_vel(self, x, y, z, vx=0.0, vy=0.0, vz=0.0, yaw=0.0):
        ps = PoseStamped()
        ps.header.stamp = rospy.Time.now()
        ps.header.frame_id = "map"
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.position.z = z
        ps.pose.orientation.z = math.sin(0.5 * yaw)
        ps.pose.orientation.w = math.cos(0.5 * yaw)
        self.pub_sp.publish(ps)

    def _stream_loop(self):
        while not rospy.is_shutdown() and self.streaming:
            x, y, z, yaw = self.target
            self.send_pos_vel(x, y, z, yaw=yaw)
            time.sleep(0.05)

    def run(self):
        rate = rospy.Rate(20)
        # Wait for MAVROS connected & pose ready
        t0 = time.time()
        while not rospy.is_shutdown() and (not self.state.connected or self.px4_pose is None or self.lio_pose is None):
            if time.time() - t0 > 30.0:
                print("[FAIL] Timeout waiting for MAVROS/FAST-LIO2!", flush=True)
                return False
            time.sleep(0.1)

        print(f"[INFO] Connected! PX4 mode={self.state.mode}, LIO ready.", flush=True)

        # Configure SITL PX4 params to allow RC-less OFFBOARD flight
        for pname, pval in [("COM_RCL_EXCEPT", 4), ("NAV_DLL_ACT", 0), ("NAV_RCL_ACT", 0), ("COM_RC_IN_MODE", 1)]:
            try:
                r = self.srv_param(pname, ParamValue(integer=pval, real=0.0))
                print(f"  [PARAM] {pname}={pval} -> ok={r.success}", flush=True)
            except Exception as e:
                print(f"[WARN] param {pname}: {e}", flush=True)

        # 1. Start continuous 20 Hz background setpoint streamer (never pauses during service calls!)
        self.target = (0.0, 0.0, 1.5, 0.0)
        self.streaming = True
        th = threading.Thread(target=self._stream_loop, daemon=True)
        th.start()
        time.sleep(2.0)

        # 2. Switch to OFFBOARD and ARM
        last_req = time.time() - 5.0
        t_start = time.time()
        while not rospy.is_shutdown() and time.time() - t_start < 25.0:
            if time.time() - last_req > 1.5:
                if self.state.mode != "OFFBOARD":
                    r = self.srv_mode(custom_mode="OFFBOARD")
                    print(f"  [REQ] OFFBOARD -> mode_sent={r.mode_sent}, cur={self.state.mode}", flush=True)
                elif not self.state.armed:
                    r = self.srv_arm(True)
                    print(f"  [REQ] ARM -> success={r.success}, result={r.result}, mode={self.state.mode}", flush=True)
                last_req = time.time()
            if self.state.mode == "OFFBOARD" and self.state.armed and self.px4_pose.position.z > 1.35:
                print(
                    f"[PASS] Takeoff complete! PX4=({self.px4_pose.position.x:.2f}, {self.px4_pose.position.y:.2f}, {self.px4_pose.position.z:.2f}), "
                    f"LIO=({self.lio_pose.position.x:.2f}, {self.lio_pose.position.y:.2f}, {self.lio_pose.position.z:.2f})",
                    flush=True,
                )
                break
            time.sleep(0.05)
        else:
            self.streaming = False
            print(f"[FAIL] Takeoff failed! mode={self.state.mode}, armed={self.state.armed}, z={self.px4_pose.position.z:.2f}", flush=True)
            return False

        # Stabilize hover for 2s
        time.sleep(2.0)

        # 3. Send Goal (10.0, 0.0, 1.5) past obstacle pillars p1(4.0, 0.5) & p2(7.5, -1.8)
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = "planning_map"
        goal.pose.position.x = 10.0
        goal.pose.position.y = 0.0
        goal.pose.position.z = 1.5
        goal.pose.orientation.w = 1.0
        self.pub_goal.publish(goal)
        print("[INFO] Published EGO-Planner goal (10.0, 0.0, 1.5)...", flush=True)

        # 4. Track /planning/pos_cmd for up to 28s
        t_fly = time.time()
        last_log = 0.0
        pillars = [(4.0, 0.5, 0.45), (7.5, -1.8, 0.55), (9.0, 2.2, 0.50), (13.0, -0.4, 0.65)]
        min_obs_dist = 99.0

        while not rospy.is_shutdown() and time.time() - t_fly < 28.0:
            if self.pos_cmd is not None:
                c = self.pos_cmd
                self.target = (c.position.x, c.position.y, max(1.0, min(2.2, c.position.z)), c.yaw)

            px, py, pz = self.px4_pose.position.x, self.px4_pose.position.y, self.px4_pose.position.z
            lx, ly, lz = self.lio_pose.position.x, self.lio_pose.position.y, self.lio_pose.position.z
            for ox, oy, r in pillars:
                d = math.hypot(px - ox, py - oy) - r
                if d < min_obs_dist:
                    min_obs_dist = d

            if time.time() - last_log >= 2.0:
                print(
                    f"  t={time.time()-t_fly:4.1f}s | PX4=({px:5.2f},{py:5.2f},{pz:4.2f}) | "
                    f"LIO=({lx:5.2f},{ly:5.2f},{lz:4.2f}) | cmds={self.pos_cmd_count} | min_clr={min_obs_dist:.2f}m",
                    flush=True,
                )
                last_log = time.time()

            if math.hypot(px - 10.0, py - 0.0) < 0.6 and time.time() - t_fly > 5.0:
                print(f"[PASS] Goal (10.0, 0.0) reached in {time.time()-t_fly:.1f}s!", flush=True)
                break
            time.sleep(0.05)

        self.streaming = False

        px, py, pz = self.px4_pose.position.x, self.px4_pose.position.y, self.px4_pose.position.z
        lx, ly, lz = self.lio_pose.position.x, self.lio_pose.position.y, self.lio_pose.position.z
        err_goal = math.hypot(px - 10.0, py - 0.0)
        err_lio_px4 = math.sqrt((px - lx) ** 2 + (py - ly) ** 2 + (pz - lz) ** 2)
        print(f"\n=== FLIGHT VERIFICATION SUMMARY ===", flush=True)
        print(f"  EGO pos_cmd received: {self.pos_cmd_count}", flush=True)
        print(f"  Final PX4 pos: ({px:.2f}, {py:.2f}, {pz:.2f}) m | Goal error: {err_goal:.2f} m", flush=True)
        print(f"  Final LIO pos: ({lx:.2f}, {ly:.2f}, {lz:.2f}) m | LIO-vs-PX4 3D diff: {err_lio_px4:.3f} m", flush=True)
        print(f"  Min obstacle clearance: {min_obs_dist:.2f} m (collision-free={min_obs_dist > 0.15})", flush=True)
        return err_goal < 1.0 and min_obs_dist > 0.15 and self.pos_cmd_count > 10


if __name__ == "__main__":
    rospy.init_node("ego_sitl_flyer")
    ok = EgoSitlFlyer().run()
    raise SystemExit(0 if ok else 1)
