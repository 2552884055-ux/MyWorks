#!/usr/bin/env python3
"""Project map goals into continuous planning coordinates and prepare home landing."""
import copy
from threading import RLock

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_srvs.srv import Trigger, TriggerResponse
from tf.transformations import quaternion_matrix, quaternion_multiply

MAP, ODOM = "map", "planning_map"


def xyz(point):
    return np.array([point.x, point.y, point.z])


def quaternion(q):
    return np.array([q.x, q.y, q.z, q.w])


def transform_pose(pose, tf_msg):
    output = copy.deepcopy(pose)
    output.header = copy.deepcopy(tf_msg.header)
    tf = tf_msg.transform
    q = quaternion(tf.rotation)
    p = quaternion_matrix(q)[:3, :3] @ xyz(pose.pose.position) + xyz(tf.translation)
    output.pose.position.x, output.pose.position.y, output.pose.position.z = p
    q = quaternion_multiply(q, quaternion(pose.pose.orientation))
    output.pose.orientation.x, output.pose.orientation.y, output.pose.orientation.z, output.pose.orientation.w = q
    return output


def valid(pose):
    q = quaternion(pose.pose.orientation)
    return (pose.header.frame_id == MAP and np.isfinite(xyz(pose.pose.position)).all() and
            np.isfinite(q).all() and abs(np.linalg.norm(q) - 1.0) < 0.01)


class GoalBridge:
    def __init__(self):
        self.lock = RLock()
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.odom, self.home, self.home_match = None, None, None
        self.return_site = None
        self.route, self.last_sent = [], None
        self.returning = False
        self.settled_since = None
        self.hover = rospy.get_param("~approach_height", 0.8)
        self.replan_distance = rospy.get_param("~goal_update_distance", 0.12)
        self.xy_tolerance = rospy.get_param("~landing_xy_tolerance", 0.12)
        self.height_tolerance = rospy.get_param("~landing_height_tolerance", 0.12)
        self.settle_time = rospy.get_param("~landing_settle_time", 1.0)
        self.output = rospy.Publisher("/planning/local_goal", PoseStamped, queue_size=1)
        self.ready = rospy.Publisher("/navigation/landing_ready", PoseStamped, queue_size=1)
        rospy.Subscriber("/body_odometry", Odometry, self.update_odom, queue_size=5)
        rospy.Subscriber("/loop_backend/home", PoseStamped, self.update_home, queue_size=1)
        rospy.Subscriber("/loop_backend/home_match", PoseStamped, self.update_match, queue_size=1)
        rospy.Subscriber("/navigation/goal", PoseStamped, lambda msg: self.set_route([msg]), queue_size=1)
        rospy.Subscriber("/navigation/route", Path, self.set_path, queue_size=1)
        rospy.Subscriber("/navigation/return_goal", PoseStamped, self.set_return_goal, queue_size=1)
        rospy.Service("/navigation/return_home", Trigger, self.return_home)
        rospy.Timer(rospy.Duration(0.2), self.update)

    def update_odom(self, msg):
        if msg.header.frame_id == ODOM and not msg.header.stamp.is_zero():
            with self.lock:
                if self.odom and msg.header.stamp < self.odom.header.stamp:
                    self.route, self.last_sent = [], None
                    self.home, self.home_match, self.return_site = None, None, None
                    self.returning, self.settled_since = False, None
                self.odom = msg

    def update_home(self, msg):
        if valid(msg):
            with self.lock:
                self.home = msg

    def update_match(self, msg):
        if msg.header.frame_id == MAP:
            with self.lock:
                self.home_match = msg.header.stamp

    def set_path(self, path):
        if path.header.frame_id != MAP:
            return
        for pose in path.poses:
            if not pose.header.frame_id:
                pose.header.frame_id = MAP
        self.set_route(path.poses)

    def set_route(self, poses):
        if not poses or not all(valid(pose) for pose in poses):
            rospy.logwarn("Global navigation requires finite map poses")
            return
        with self.lock:
            self.route, self.last_sent = poses, None
            self.returning, self.settled_since = False, None

    def set_return_goal(self, msg):
        if not valid(msg):
            return
        with self.lock:
            if self.home is None or np.linalg.norm(xyz(msg.pose.position) - xyz(self.home.pose.position)) > 0.5:
                rospy.logwarn("Landing site must lie within 0.5 m of the mapped home keyframe")
                return
            self.begin_return(msg)

    def begin_return(self, site):
        self.route, self.last_sent = [], None
        self.returning, self.settled_since = True, None
        self.return_site = site

    def return_home(self, _):
        with self.lock:
            if self.home is None:
                return TriggerResponse(False, "Home keyframe unavailable")
            self.begin_return(self.home)
            return TriggerResponse(True, "Returning to the registered home site")

    @staticmethod
    def fresh(stamp, now, timeout):
        return stamp is not None and 0 <= (now - stamp).to_sec() <= timeout

    def update(self, _):
        with self.lock:
            now = rospy.Time.now()
            if not (self.returning or self.route) or not self.odom or not self.fresh(self.odom.header.stamp, now, 0.5):
                self.settled_since = None
                return
            try:
                tf_msg = self.buffer.lookup_transform(ODOM, MAP, rospy.Time(0))
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                self.settled_since = None
                return
            if not self.fresh(tf_msg.header.stamp, now, 0.5):
                self.settled_since = None
                return
            target = self.return_site if self.returning else self.route[0]
            if target is None:
                return
            local = transform_pose(target, tf_msg)
            pad = None
            if self.returning:
                pad = copy.deepcopy(local)
                local.pose.position.z += self.hover
            pos = xyz(local.pose.position)
            error = pos - xyz(self.odom.pose.pose.position)
            if self.last_sent is None or np.linalg.norm(pos - self.last_sent) >= self.replan_distance:
                self.output.publish(local)
                self.last_sent = pos
            if not self.returning:
                if len(self.route) > 1 and np.linalg.norm(error) < 0.35:
                    self.route.pop(0)
                    self.last_sent = None
                return
            stable = (np.linalg.norm(error[:2]) <= self.xy_tolerance
                      and abs(error[2]) <= self.height_tolerance
                      and np.linalg.norm(xyz(self.odom.twist.twist.linear)) <= 0.12
                      and self.fresh(self.home_match, now, 2.5))
            if not stable:
                self.settled_since = None
                return
            if self.settled_since is None:
                self.settled_since = now
            if (now - self.settled_since).to_sec() >= self.settle_time:
                pad.header.stamp = now
                self.ready.publish(pad)


if __name__ == "__main__":
    rospy.init_node("global_goal_bridge")
    GoalBridge()
    rospy.spin()
