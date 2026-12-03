#!/usr/bin/env python3
"""Gravity-aligned LiDAR loop closure and REP-105 map correction."""
import math
from dataclasses import dataclass

import cv2
import message_filters
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from visualization_msgs.msg import Marker, MarkerArray

MAP, ODOM = "map", "planning_map"


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def relative(origin, pose):
    return np.r_[rotation(origin[3]).T @ (pose[:3] - origin[:3]), wrap(pose[3] - origin[3])]


def compose(origin, offset):
    return np.r_[origin[:3] + rotation(origin[3]) @ offset[:3], wrap(origin[3] + offset[3])]


def point(msg):
    return np.array([msg.x, msg.y, msg.z])


def pose_message(frame, stamp, pose):
    msg = PoseStamped()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pose[:3]
    (msg.pose.orientation.x, msg.pose.orientation.y,
     msg.pose.orientation.z, msg.pose.orientation.w) = quaternion_from_euler(0, 0, pose[3])
    return msg


@dataclass
class Keyframe:
    stamp: object
    odom: np.ndarray
    points: np.ndarray


def scan_points(msg, position):
    # The body adapter publishes packed XYZ. This also handles padding and field order.
    fields = {field.name: field.offset for field in msg.fields if field.datatype == 7}
    dtype = ">f4" if msg.is_bigendian else "<f4"
    xyz = [
        np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data, offset=fields[axis],
                   strides=(msg.row_step, msg.point_step)).ravel()
        for axis in "xyz"
    ]
    points = np.column_stack(xyz).astype(np.float32)
    points -= position.astype(np.float32)
    radius = np.linalg.norm(points, axis=1)
    points = points[np.isfinite(radius) & (radius > 0.6) & (radius < 14.0)]
    return voxelize(points)


def voxelize(points):
    voxels = np.floor(points / 0.16).astype(np.int32)
    _, indices, counts = np.unique(voxels, axis=0, return_inverse=True, return_counts=True)
    sums = np.column_stack([np.bincount(indices, weights=p) for p in points.T])
    cloud = (sums / counts[:, None]).astype(np.float32)
    return np.ascontiguousarray(cloud[::max(1, math.ceil(len(cloud) / 3000))])


def register(source, target, initial, max_error, min_overlap, max_condition):
    """Point-to-plane ICP in gravity-aligned axes, with symmetric overlap and conditioning checks."""
    tree = cv2.flann_Index(target, dict(algorithm=1, trees=4))
    neighbors, _ = tree.knnSearch(target, 9, params=dict(checks=32))
    patches = target[neighbors]
    patches -= patches.mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(patches.transpose(0, 2, 1) @ patches)
    normals = vectors[:, :, 0]
    planar = (values[:, 0] < 0.15 * values[:, 1]) & (values[:, 1] > 0.004)
    estimate = initial.copy()
    for cutoff, iterations in ((1.2, 12), (0.45, 15)):
        for _ in range(iterations):
            rotated = source @ rotation(estimate[3]).T
            query = np.ascontiguousarray(rotated + estimate[:3], dtype=np.float32)
            ids, distance = tree.knnSearch(query, 1, params=dict(checks=32))
            ids, distance = ids[:, 0], distance[:, 0]
            inliers = (distance < cutoff ** 2) & planar[ids]
            if inliers.sum() < 100:
                return None
            n = normals[ids[inliers]]
            p = rotated[inliers]
            error = np.sum(n * (query[inliers] - target[ids[inliers]]), axis=1)
            jacobian = np.column_stack((n, -n[:, 0] * p[:, 1] + n[:, 1] * p[:, 0]))
            weights = np.minimum(1, 0.12 / np.maximum(np.abs(error), 1e-6))
            system = jacobian.T @ (weights[:, None] * jacobian)
            if np.linalg.cond(system) > max_condition:
                return None
            delta = np.linalg.solve(system, -jacobian.T @ (weights * error))
            if not np.isfinite(delta).all() or np.linalg.norm(delta[:3]) > 2:
                return None
            estimate += delta
            if np.linalg.norm(delta) < 0.001:
                break
    query = np.ascontiguousarray(source @ rotation(estimate[3]).T + estimate[:3], dtype=np.float32)
    _, forward = tree.knnSearch(query, 1, params=dict(checks=32))
    reverse_tree = cv2.flann_Index(query, dict(algorithm=1, trees=4))
    _, reverse = reverse_tree.knnSearch(target, 1, params=dict(checks=32))
    overlap = min(np.mean(forward < 0.35 ** 2), np.mean(reverse < 0.35 ** 2))
    rmse = np.sqrt(forward[forward < 0.35 ** 2].mean()) if overlap else np.inf
    if overlap < min_overlap or rmse > max_error:
        return None
    return estimate, overlap, rmse


class LoopBackend:
    def __init__(self):
        cv2.setNumThreads(1)
        self.anchor = np.array(rospy.get_param("~map_origin_xyz_yaw", [0, 0, 0, 0]), dtype=float)
        if self.anchor.shape != (4,) or not np.isfinite(self.anchor).all():
            raise ValueError("map_origin_xyz_yaw requires xyz in metres and yaw in radians")
        self.radius = rospy.get_param("~search_radius", 5.0)
        self.min_age = rospy.get_param("~min_loop_age", 25.0)
        self.min_travel = rospy.get_param("~min_loop_travel", 15.0)
        self.min_overlap = rospy.get_param("~min_overlap", 0.66)
        self.max_error = rospy.get_param("~max_rmse", 0.20)
        self.keyframe_distance = rospy.get_param("~keyframe_distance", 2.0)
        self.home_registration_range = rospy.get_param("~home_registration_range", [2.5, 10.0])
        self.home_match_radius = rospy.get_param("~home_match_radius", 1.1)
        self.tf = tf2_ros.TransformBroadcaster()
        self.home_pub = rospy.Publisher("/loop_backend/home", PoseStamped, queue_size=1, latch=True)
        self.fix_pub = rospy.Publisher("/loop_backend/home_match", PoseStamped, queue_size=1)
        self.pose_pub = rospy.Publisher("/loop_backend/global_pose", PoseStamped, queue_size=10)
        self.path_pub = rospy.Publisher("/loop_backend/path", Path, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher("/loop_backend/markers", MarkerArray, queue_size=2, latch=True)
        self.reset()
        self.odometry_sub = rospy.Subscriber("/body_odometry", Odometry, self.broadcast, queue_size=20)
        self.odometry = message_filters.Subscriber("/body_odometry", Odometry, queue_size=20)
        self.cloud = message_filters.Subscriber("/planning/cloud_registered", PointCloud2, queue_size=2,
                                                buff_size=4 * 1024 * 1024)
        self.sync = message_filters.TimeSynchronizer([self.odometry, self.cloud], 8)
        self.sync.registerCallback(self.scan)

    def reset(self):
        self.frames, self.edges = [], []
        self.correction = self.anchor.copy()
        self.travel = 0.0
        self.last_attempt = None
        self.pending = None
        self.last_odom = None
        self.last_loop = None
        self.home_scans = []
        self.dense_odom = []
        self.dense_path_poses = []
        self.home_global = None

    def publish_markers(self, stamp, current_global):
        if self.home_global is None:
            return
        start = self.home_global[:3]
        end = current_global[:3]
        dist = float(np.linalg.norm(end - start))
        arr = MarkerArray()

        def sphere(mid, pos, rgba, diameter):
            m = Marker()
            m.header.frame_id, m.header.stamp = MAP, stamp
            m.ns, m.id, m.type, m.action = "start_end", mid, Marker.SPHERE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = diameter
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            return m

        def label(mid, pos, z_off, text, rgba):
            m = Marker()
            m.header.frame_id, m.header.stamp = MAP, stamp
            m.ns, m.id, m.type, m.action = "start_end", mid, Marker.TEXT_VIEW_FACING, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = pos[0], pos[1], pos[2] + z_off
            m.pose.orientation.w = 1.0
            m.scale.z = 0.22
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            m.text = text
            return m

        arr.markers = [
            sphere(0, start, (0.1, 0.95, 0.2, 0.95), 0.16),
            label(1, start, -0.25, "START (0,0,0)", (0.2, 1.0, 0.3, 1.0)),
            sphere(2, end, (1.0, 0.85, 0.0, 0.95), 0.14),
            label(3, end, 0.32, f"END (err={dist:.2f}m)", (1.0, 0.9, 0.1, 1.0)),
        ]
        self.marker_pub.publish(arr)

    @staticmethod
    def odom_pose(msg):
        q = msg.pose.pose.orientation
        return np.r_[point(msg.pose.pose.position), euler_from_quaternion([q.x, q.y, q.z, q.w])[2]]

    def broadcast(self, msg):
        if msg.header.frame_id != ODOM or msg.header.stamp.is_zero():
            return
        correction = self.correction
        current = self.odom_pose(msg)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = MAP
        tf_msg.child_frame_id = ODOM
        tf_msg.transform.translation.x, tf_msg.transform.translation.y, tf_msg.transform.translation.z = correction[:3]
        tf_msg.transform.rotation = pose_message(MAP, msg.header.stamp, correction).pose.orientation
        self.tf.sendTransform(tf_msg)
        global_pose = compose(correction, current)
        global_msg = pose_message(MAP, msg.header.stamp, global_pose)
        self.pose_pub.publish(global_msg)
        self.publish_markers(msg.header.stamp, global_pose)
        if not self.dense_odom or msg.header.stamp > self.dense_odom[-1][0]:
            self.dense_odom.append((msg.header.stamp, current))
            self.dense_path_poses.append(global_msg)
            path = Path()
            path.header.frame_id, path.header.stamp = MAP, msg.header.stamp
            path.poses = self.dense_path_poses
            self.path_pub.publish(path)

    def scan(self, odom, cloud):
        stamp = odom.header.stamp
        if odom.header.frame_id != ODOM or cloud.header.frame_id != ODOM or stamp.is_zero():
            return
        current = self.odom_pose(odom)
        if not np.isfinite(current).all():
            return
        if self.last_odom is not None:
            previous_stamp, previous_pose = self.last_odom
            if stamp <= previous_stamp:
                if stamp < previous_stamp:
                    self.reset()
                return
            self.travel += np.linalg.norm(current[:3] - previous_pose[:3])
        self.last_odom = stamp, current
        speed = np.linalg.norm(point(odom.twist.twist.linear))
        if not self.frames and speed > 0.12:
            return
        is_key = not self.frames or np.linalg.norm(current[:3] - self.frames[-1].odom[:3]) >= self.keyframe_distance
        home = self.frames[0] if self.frames else None
        home_sample = home is not None and len(self.home_scans) < 5 and speed <= 0.12 and (
            np.linalg.norm(current[:3] - home.odom[:3]) < 0.08 and
            (stamp - self.home_scans[-1][0]).to_sec() >= 0.25 and (stamp - home.stamp).to_sec() <= 3
        )
        candidates = []
        interval = 0.35 if home is not None and np.linalg.norm(current[:3] - home.odom[:3]) < self.radius else 1.0
        if self.frames and self.travel >= self.min_travel and (
                self.last_attempt is None or (stamp - self.last_attempt).to_sec() >= interval):
            for i, frame in enumerate(self.frames):
                distance = np.linalg.norm(current[:3] - frame.odom[:3])
                if distance <= self.radius and (stamp - frame.stamp).to_sec() >= self.min_age:
                    candidates.append((i != 0, distance, i))
        if not is_key and not candidates and not home_sample:
            return
        try:
            points = scan_points(cloud, current[:3])
        except (KeyError, ValueError) as exc:
            rospy.logwarn_throttle(5, "Loop cloud rejected: %s", exc)
            return
        if len(points) < 150:
            return
        frame = Keyframe(stamp, current, points)
        if not self.frames:
            self.frames.append(frame)
            self.home_scans.append((stamp, points))
            self.home_global = compose(self.anchor, frame.odom)
            self.home_pub.publish(pose_message(MAP, stamp, self.home_global))
            self.publish_markers(stamp, self.home_global)
            return
        if home_sample:
            self.home_scans.append((stamp, points + current[:3].astype(np.float32) - home.odom[:3].astype(np.float32)))
            home.points = voxelize(np.concatenate([scan for _, scan in self.home_scans]))
        if candidates:
            self.last_attempt = stamp
            if self.try_loop(frame, sorted(candidates)[:2]):
                return
        if is_key:
            self.frames.append(frame)

    def try_loop(self, frame, candidates):
        for _, _, index in candidates:
            ref = self.frames[index]
            predicted = np.r_[frame.odom[:3] - ref.odom[:3], 0.0]
            seeds = [predicted, np.zeros(4)] if index == 0 else [predicted]
            minimum = self.min_overlap if index == 0 else max(0.76, self.min_overlap)
            clouds = [(frame.points, ref.points)]
            if index == 0:
                # Exclude the aircraft and nearby moving objects during final docking.
                # Mid-range structure also limits leverage from the far end of a corridor.
                lo, hi = self.home_registration_range
                cropped = []
                for cloud in clouds[0]:
                    distance = np.linalg.norm(cloud, axis=1)
                    cropped.append(np.ascontiguousarray(cloud[(distance >= lo) & (distance <= hi)]))
                if min(map(len, cropped)) >= 150:
                    clouds.insert(0, cropped)
            fits = []
            for source, target in clouds:
                fits = [fit for seed in seeds for fit in
                        [register(source, target, seed, self.max_error, minimum, 1800)] if fit is not None]
                if fits:
                    break
            if not fits:
                continue
            estimate, overlap, rmse = max(fits, key=lambda item: item[1] - item[2])
            if np.linalg.norm(estimate[:3] - predicted[:3]) > self.radius or abs(estimate[3]) > 0.22:
                continue
            matched = np.r_[ref.odom[:3] + estimate[:3], wrap(frame.odom[3] + estimate[3])]
            constraint = relative(ref.odom, matched)
            correction = compose(matched, relative(frame.odom, np.zeros(4)))
            pending = self.pending
            self.pending = index, frame.stamp, correction
            if (pending is None or pending[0] != index or (frame.stamp - pending[1]).to_sec() > 4 or
                    np.linalg.norm(correction[:3] - pending[2][:3]) > 0.24 or
                    abs(wrap(correction[3] - pending[2][3])) > 0.06):
                continue
            # Keep observing the landing site without continually adding redundant graph constraints.
            previous = self.last_loop
            if (previous is None or previous[0] != index or
                    np.linalg.norm(previous[1] - frame.odom[:3]) > 0.35 or index == 0):
                self.frames.append(frame)
                newest = len(self.frames) - 1
                if previous is not None and index == 0 and previous[0] == 0:
                    self.edges = [edge for edge in self.edges if edge[0] != 0]
                self.edges.append((index, newest, constraint))
                global_poses, dense_global = self.optimize()
                self.correction = compose(global_poses[-1], relative(frame.odom, np.zeros(4)))
                self.last_loop = index, frame.odom[:3]
                self.dense_path_poses = [pose_message(MAP, st, pose) for st, pose in dense_global]
                path = Path()
                path.header.frame_id, path.header.stamp = MAP, frame.stamp
                path.poses = self.dense_path_poses
                self.path_pub.publish(path)
                self.publish_markers(frame.stamp, global_poses[-1])
                rospy.loginfo("Loop %d -> %d overlap=%.3f rmse=%.3f correction=%.3f",
                              index, newest, overlap, rmse, np.linalg.norm(self.correction[:3] - self.anchor[:3]))
            if index == 0 and np.linalg.norm(constraint[:2]) <= self.home_match_radius:
                self.fix_pub.publish(pose_message(MAP, frame.stamp, compose(self.correction, frame.odom)))
            return True
        return False

    def optimize(self):
        # Condense the odometry chain between loop endpoints. Each segment's
        # variance grows with distance, then interpolate its solved correction.
        last = len(self.frames) - 1
        ids = sorted({0, last} | {i for a, b, _ in self.edges for i in (a, b)})
        index = {node: k for k, node in enumerate(ids)}
        local = np.array([node.odom for node in self.frames])
        poses = np.array([compose(self.correction, local[i]) for i in ids])
        poses[0] = compose(self.anchor, local[0])
        length = np.r_[0, np.cumsum(np.maximum(0.1, np.linalg.norm(np.diff(local[:, :3], axis=0), axis=1)))]
        factors = []
        for a, b in zip(ids, ids[1:]):
            scale = np.sqrt(length[b] - length[a])
            factors.append((index[a], index[b], relative(local[a], local[b]), np.array([1, 1, 1, 4]) / scale))
        factors.extend((index[a], index[b], measurement, np.array([25, 25, 25, 60]))
                       for a, b, measurement in self.edges)
        for _ in range(7):
            jacobian = np.zeros((4 * len(factors), 4 * len(ids)))
            residual = np.empty(4 * len(factors))
            for k, (a, b, measurement, weight) in enumerate(factors):
                expected = relative(poses[a], poses[b])
                rows = slice(4*k, 4*k+4)
                residual[rows] = weight * (expected - measurement)
                residual[4*k+3] = weight[3] * wrap(expected[3] - measurement[3])
                rot = rotation(poses[a, 3]).T
                jacobian[rows, 4*a:4*a+4] = weight[:, None] * np.block([
                    [-rot, np.array([[expected[1]], [-expected[0]], [0]])],
                    [np.zeros((1, 3)), np.array([[-1]])],
                ])
                jacobian[rows, 4*b:4*b+4] = weight[:, None] * np.block([
                    [rot, np.zeros((3, 1))], [np.zeros((1, 3)), np.array([[1]])],
                ])
            delta = np.linalg.lstsq(jacobian[:, 4:], -residual, rcond=None)[0].reshape(-1, 4)
            poses[1:] += delta
            if np.linalg.norm(delta) < 1e-5:
                break
        corrections = np.array([compose(pose, relative(local[node], np.zeros(4)))
                                for node, pose in zip(ids, poses)])
        interpolated = np.column_stack([
            np.interp(length, length[ids], np.unwrap(corrections[:, d]) if d == 3 else corrections[:, d])
            for d in range(4)
        ])
        key_global = [compose(corr, pose) for corr, pose in zip(interpolated, local)]
        # Interpolate solved corrections onto every 10 Hz odometry sample for a smooth global path.
        dense_snap = list(self.dense_odom)
        if dense_snap:
            key_t = np.array([node.stamp.to_sec() for node in self.frames])
            dense_t = np.array([st.to_sec() for st, _ in dense_snap])
            dense_corr = np.column_stack([
                np.interp(dense_t, key_t, np.unwrap(interpolated[:, d]) if d == 3 else interpolated[:, d])
                for d in range(4)
            ])
            dense_global = [(st, compose(c, pose)) for (st, pose), c in zip(dense_snap, dense_corr)]
        else:
            dense_global = [(node.stamp, pose) for node, pose in zip(self.frames, key_global)]
        return key_global, dense_global


if __name__ == "__main__":
    rospy.init_node("loop_backend")
    LoopBackend()
    rospy.spin()
