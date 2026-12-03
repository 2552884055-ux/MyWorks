#!/usr/bin/env python3
"""Drive the PX4Ctrl replay state machine with simulated FCU feedback."""
import copy
import math

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import RCIn, State
from mavros_msgs.srv import SetMode, SetModeResponse
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion


class OfflineControlInputs:
    def __init__(self):
        self.odom = None
        self.first_odom_time = None
        self.first_command = None
        self.mode = "POSCTL"
        self.offboard_since = None
        self.goal_sent = False
        self.phase = None
        self.auto_goal = rospy.get_param("~auto_goal", True)
        self.synthetic_tof = rospy.get_param("~synthetic_tof", True)
        self.clearance = rospy.get_param("~front_clearance", 1.5)
        self.obstacle = rospy.get_param("~front_obstacle", 0.25)
        self.clear_duration = rospy.get_param("~clear_duration", 3.0)
        if self.synthetic_tof and not (
            0.03 <= self.obstacle < self.clearance <= 2.0
            and math.isfinite(self.clear_duration) and self.clear_duration > 0
        ):
            raise ValueError("Require 0.03 <= front_obstacle < front_clearance <= 2.0 and clear_duration > 0")

        self.state_pub = rospy.Publisher("mavros/state", State, queue_size=1)
        self.rc_pub = rospy.Publisher("mavros/rc/in", RCIn, queue_size=1)
        self.imu_pub = rospy.Publisher("mavros/imu/data", Imu, queue_size=1)
        self.goal_pub = rospy.Publisher("/planning/local_goal", PoseStamped, queue_size=1)
        self.phase_pub = rospy.Publisher("tof_phase", String, queue_size=1, latch=True)
        self.range_pubs = {
            direction: rospy.Publisher("tof/" + direction, Range, queue_size=1)
            for direction in ("front", "rear", "left", "right")
        } if self.synthetic_tof else {}
        rospy.Subscriber("/body_odometry", Odometry, self.on_odom, queue_size=1)
        rospy.Subscriber("/position_cmd", PositionCommand, self.on_command, queue_size=1)
        rospy.Service("mavros/set_mode", SetMode, self.set_mode)
        if not self.synthetic_tof:
            self.set_phase("recorded")
        rospy.Timer(rospy.Duration(0.02), self.tick)

    def on_odom(self, msg):
        if msg.header.frame_id == "planning_map" and not msg.header.stamp.is_zero():
            self.odom = msg
            if self.first_odom_time is None:
                self.first_odom_time = msg.header.stamp

    def on_command(self, msg):
        if (self.offboard_since is not None and self.first_command is None
                and msg.header.frame_id == "planning_map"
                and msg.trajectory_flag == PositionCommand.TRAJECTORY_STATUS_READY):
            self.first_command = msg.header.stamp

    def set_mode(self, req):
        self.mode = req.custom_mode
        if self.mode == "OFFBOARD":
            self.offboard_since = rospy.Time.now()
        else:
            self.offboard_since = None
        return SetModeResponse(mode_sent=True)

    def set_phase(self, phase):
        if phase != self.phase:
            self.phase = phase
            self.phase_pub.publish(String(data=phase))
            rospy.loginfo("Offline ToF input phase: %s", phase)

    def publish_ranges(self, now):
        blocked = self.first_command is not None and (now - self.first_command).to_sec() >= self.clear_duration
        self.set_phase("synthetic_blocked" if blocked else "synthetic_clear")
        for direction, publisher in self.range_pubs.items():
            msg = Range()
            msg.header.stamp = now
            msg.header.frame_id = "tof_" + direction
            msg.radiation_type = Range.INFRARED
            msg.field_of_view = 0.44
            msg.min_range, msg.max_range = 0.03, 2.0
            msg.range = self.obstacle if direction == "front" and blocked else self.clearance
            publisher.publish(msg)

    def tick(self, _event):
        now = rospy.Time.now()
        odom = self.odom
        if self.synthetic_tof:
            self.publish_ranges(now)
        if odom is None:
            return

        age = (now - odom.header.stamp).to_sec()
        if not 0 <= age <= 0.4:
            return
        imu = Imu()
        imu.header.stamp = now
        imu.orientation = odom.pose.pose.orientation
        imu.linear_acceleration.z = 9.81
        self.imu_pub.publish(imu)

        elapsed = (now - self.first_odom_time).to_sec()
        # Deliver initial odometry and IMU before releasing the controller's startup wait.
        if elapsed < 0.25:
            return
        self.state_pub.publish(State(connected=True, armed=True, mode=self.mode))
        # Repeat the manual-to-hover transition if the controller was still starting.
        hover = self.mode == "OFFBOARD" or (elapsed >= 2 and (elapsed - 2) % 2 < 1.5)
        self.rc_pub.publish(RCIn(channels=[1500] * 4 + [2000 if hover else 1000, 2000, 1000, 1000]))

        if (self.auto_goal and not self.goal_sent and self.offboard_since is not None
                and (now - self.offboard_since).to_sec() >= 0.3 and self.goal_pub.get_num_connections()):
            self.publish_goal(now, odom)

    def publish_goal(self, now, odom):
        goal = PoseStamped()
        goal.header.frame_id = "planning_map"
        goal.header.stamp = now
        goal.pose = copy.deepcopy(odom.pose.pose)
        q = goal.pose.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        goal.pose.position.x += 3.0 * math.cos(yaw)
        goal.pose.position.y += 3.0 * math.sin(yaw)
        self.goal_sent = True
        self.goal_pub.publish(goal)
        rospy.loginfo("Sent EGO a local goal 3 m ahead for the offline control test")


if __name__ == "__main__":
    rospy.init_node("offline_control_inputs")
    OfflineControlInputs()
    rospy.spin()
