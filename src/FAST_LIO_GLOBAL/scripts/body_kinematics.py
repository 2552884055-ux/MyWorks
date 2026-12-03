#!/usr/bin/env python3
"""Convert MyWorks FAST-LIO world-frame velocity and IMU pose to vehicle-center motion."""

from collections import deque
from threading import Lock

import numpy as np
import rospy
import tf2_ros
from fast_lio_global.msg import BodyKinematics
from geometry_msgs.msg import Point, PoseStamped, Quaternion, TransformStamped, Vector3
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, PointCloud2, PointField
from tf.transformations import (euler_matrix, quaternion_conjugate, quaternion_from_matrix,
                                quaternion_matrix, quaternion_multiply)


def orientation(rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    return Quaternion(*quaternion_from_matrix(matrix))


def frame_transform(parent, child, stamp, translation, rotation):
    transform = TransformStamped()
    transform.header.frame_id = parent
    transform.header.stamp = stamp
    transform.child_frame_id = child
    transform.transform.translation = Vector3(*translation)
    transform.transform.rotation = rotation
    return transform


class BodyKinematicsNode:
    def __init__(self):
        imu_position = np.asarray(rospy.get_param("~imu_position"), dtype=float)
        angles = np.radians(rospy.get_param("~imu_rpy_deg"))
        if any(v.shape != (3,) or not np.isfinite(v).all() for v in (imu_position, angles)):
            raise ValueError("imu_position and imu_rpy_deg each require three finite values")
        self.imu_from_body = euler_matrix(*angles)[:3, :3].T
        self.center_in_imu = -self.imu_from_body @ imu_position
        self.lidar_t = np.asarray(rospy.get_param("/mapping/extrinsic_T", [-0.011, -0.02329, 0.04412]), dtype=float)
        self.lidar_r = np.asarray(rospy.get_param("/mapping/extrinsic_R", [1, 0, 0, 0, 1, 0, 0, 0, 1]), dtype=float).reshape(3, 3)
        self.radar_t = np.asarray(rospy.get_param("/radar/extrinsic_T", [0.0, 0.0, 0.0]), dtype=float)
        self.radar_r = np.asarray(rospy.get_param("/radar/extrinsic_R", [1, 0, 0, 0, 1, 0, 0, 0, 1]), dtype=float).reshape(3, 3)
        self.radar_frame = rospy.get_param("/radar/frame_id", "mmwave_radar")
        self.previous_stamp = None
        self.alignment = None
        self.imu_samples = deque(maxlen=600)
        self.imu_lock = Lock()
        self.static_tf = tf2_ros.StaticTransformBroadcaster()
        self.vehicle_tf = tf2_ros.TransformBroadcaster()
        self.publisher = rospy.Publisher("/body_kinematics", BodyKinematics, queue_size=10)
        self.odom_pub = rospy.Publisher("/body_odometry", Odometry, queue_size=10)
        self.path_pub = rospy.Publisher("/body_path", Path, queue_size=2)
        self.body_path = Path()
        self.body_path.header.frame_id = "planning_map"
        self.cloud_pub = rospy.Publisher("/planning/cloud_registered", PointCloud2, queue_size=2)
        self.imu_sub = rospy.Subscriber(rospy.get_param("common/imu_topic", "/livox/imu"), Imu,
                                        self.collect_imu, queue_size=200)
        self.cloud_sub = rospy.Subscriber("/cloud_registered", PointCloud2, self.convert_cloud,
                                          queue_size=1, buff_size=8 * 1024 * 1024)
        self.subscriber = rospy.Subscriber("/Odometry", Odometry, self.convert, queue_size=10)

    def collect_imu(self, msg):
        a, w = msg.linear_acceleration, msg.angular_velocity
        t = msg.header.stamp.to_sec()
        with self.imu_lock:
            if self.imu_samples and t < self.imu_samples[-1][0]:
                self.imu_samples.clear()
            self.imu_samples.append((t, (a.x, a.y, a.z), (w.x, w.y, w.z)))

    def align_map(self, stamp, world_from_imu, world_from_body, center):
        # During stationary initialization, the MID360 accelerometer measures up in units of g.
        t = stamp.to_sec()
        with self.imu_lock:
            samples = [s for s in self.imu_samples if t - 0.35 <= s[0] <= t]
        if len(samples) < 10 or samples[-1][0] - samples[0][0] < 0.20 or t - samples[-1][0] > 0.05:
            return
        acc = np.array([s[1] for s in samples])
        gyro = np.array([s[2] for s in samples])
        if not (np.all(np.abs(np.linalg.norm(acc, axis=1) - 1) < 0.10)
                and np.all(np.linalg.norm(gyro, axis=1) < 0.15)):
            return
        up = world_from_imu @ acc.mean(axis=0)
        if np.linalg.norm(up) < 0.9:
            return
        up /= np.linalg.norm(up)
        left = np.cross(up, world_from_body[:, 0])
        if np.linalg.norm(left) < 1e-4:
            return
        left /= np.linalg.norm(left)
        rotation = np.stack((np.cross(left, up), left, up))
        static_transforms = [
            frame_transform("planning_map", "camera_init", stamp, -rotation @ center, orientation(rotation)),
            frame_transform("mid360_imu", "mid360_lidar", stamp, self.lidar_t, orientation(self.lidar_r)),
            frame_transform("mid360_imu", "mmwave_radar", stamp, self.radar_t, orientation(self.radar_r)),
        ]
        self.static_tf.sendTransform(static_transforms)
        self.alignment = rotation, center, stamp

    def convert_cloud(self, msg):
        alignment = self.alignment
        if (alignment is None or msg.header.frame_id != "camera_init" or msg.header.stamp < alignment[2]
                or not self.cloud_pub.get_num_connections()):
            return
        rotation, origin, _ = alignment
        fields = {field.name: field for field in msg.fields}
        endian = ">" if msg.is_bigendian else "<"
        types = {PointField.FLOAT32: "f4", PointField.FLOAT64: "f8"}
        try:
            axes = [np.ndarray((msg.height, msg.width), dtype=endian + types[fields[name].datatype],
                               buffer=msg.data, offset=fields[name].offset,
                               strides=(msg.row_step, msg.point_step)) for name in ("x", "y", "z")]
        except (KeyError, ValueError, TypeError) as exc:
            rospy.logwarn_throttle(5, "Invalid registered point cloud: %s", exc)
            return
        points = (np.stack(axes, axis=-1) - origin) @ rotation.T
        cloud = PointCloud2()
        cloud.header.frame_id = "planning_map"
        cloud.header.stamp = msg.header.stamp
        cloud.height, cloud.width = msg.height, msg.width
        cloud.fields = [PointField(name, i * 4, PointField.FLOAT32, 1) for i, name in enumerate("xyz")]
        cloud.point_step, cloud.row_step = 12, msg.width * 12
        cloud.is_dense = msg.is_dense
        cloud.data = points.astype("<f4").tobytes()
        self.cloud_pub.publish(cloud)

    def convert(self, msg):
        stamp = msg.header.stamp
        if stamp.is_zero() or msg.header.frame_id != "camera_init" or msg.child_frame_id not in ("mid360_imu", "body"):
            return
        pose = msg.pose.pose
        q = pose.orientation
        quat = np.array([q.x, q.y, q.z, q.w])
        p = pose.position
        v = msg.twist.twist.linear
        if not np.isfinite([*quat, p.x, p.y, p.z, v.x, v.y, v.z]).all() or np.linalg.norm(quat) < 1e-8:
            return
        quat /= np.linalg.norm(quat)
        world_from_imu = quaternion_matrix(quat)[:3, :3]
        world_from_body = world_from_imu @ self.imu_from_body
        offset = world_from_imu @ self.center_in_imu
        center = np.array([p.x, p.y, p.z]) + offset

        restarting = self.previous_stamp is None or stamp < self.previous_stamp
        if restarting:
            self.alignment = None
            self.body_path.poses.clear()
        if self.alignment is None and np.linalg.norm([v.x, v.y, v.z]) < 0.15:
            self.align_map(stamp, world_from_imu, world_from_body, center)
        if restarting:
            self.origin = center
            self.start_from_world = world_from_body.T
            self.previous_stamp, self.previous_quat = stamp, quat
            return
        dt = (stamp - self.previous_stamp).to_sec()
        if dt == 0:
            return
        delta = quaternion_multiply(quat, quaternion_conjugate(self.previous_quat))
        self.previous_stamp, self.previous_quat = stamp, quat
        if dt > 0.5:  # A long data gap cannot resolve the current angular velocity.
            return
        if delta[3] < 0:
            delta = -delta
        sine = np.linalg.norm(delta[:3])
        factor = 2.0 * np.arctan2(sine, delta[3]) / sine if sine > 1e-8 else 2.0
        omega_world = delta[:3] * (factor / dt)
        velocity = np.array([v.x, v.y, v.z]) + np.cross(omega_world, offset)

        output = BodyKinematics()
        output.header.stamp = stamp
        output.header.frame_id = "body_start"
        output.position = Point(*(self.start_from_world @ (center - self.origin)))
        output.linear_velocity = Vector3(*(self.start_from_world @ velocity))
        output.body_linear_velocity = Vector3(*(world_from_body.T @ velocity))
        self.publisher.publish(output)

        if self.alignment is None:
            rospy.logwarn_throttle(5, "Waiting for stationary MID360 IMU samples to align planning_map")
            return
        rotation, origin, _ = self.alignment
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "planning_map"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position = Point(*(rotation @ (center - origin)))
        odom.pose.pose.orientation = orientation(rotation @ world_from_body)
        odom.twist.twist.linear = output.body_linear_velocity
        odom.twist.twist.angular = Vector3(*(world_from_body.T @ omega_world))
        self.odom_pub.publish(odom)
        pose_stamped = PoseStamped()
        pose_stamped.header = odom.header
        pose_stamped.pose = odom.pose.pose
        self.body_path.header.stamp = stamp
        self.body_path.poses.append(pose_stamped)
        self.path_pub.publish(self.body_path)
        self.vehicle_tf.sendTransform(frame_transform("planning_map", "base_link", stamp,
                                                     rotation @ (center - origin), odom.pose.pose.orientation))


if __name__ == "__main__":
    rospy.init_node("body_kinematics")
    node = BodyKinematicsNode()
    rospy.spin()
