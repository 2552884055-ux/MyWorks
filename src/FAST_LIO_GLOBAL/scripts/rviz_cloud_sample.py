#!/usr/bin/env python3
"""Reduce the point and frame counts carried by the RViz-only cloud topic."""

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2


class RvizCloudSample:
    def __init__(self):
        self.stride = rospy.get_param("~stride", 10)
        hz = rospy.get_param("~max_hz", 3.0)
        if not isinstance(self.stride, int) or self.stride < 1 or not np.isfinite(hz) or hz < 0:
            raise ValueError("stride must be a positive integer and max_hz must be nonnegative")
        self.period = rospy.Duration.from_sec(1.0 / hz) if hz else rospy.Duration()
        self.last_stamp = None
        self.offset = 0
        self.output = rospy.Publisher("/visualization/cloud_registered", PointCloud2, queue_size=1)
        self.input = rospy.Subscriber("/cloud_registered", PointCloud2, self.sample,
                                      queue_size=1, buff_size=8 * 1024 * 1024)

    def sample(self, msg):
        stamp = msg.header.stamp
        count = msg.height * msg.width
        if not self.output.get_num_connections() or not count or not msg.point_step:
            return
        if self.last_stamp is not None and self.last_stamp <= stamp < self.last_stamp + self.period:
            return

        try:
            points = np.ndarray((msg.height, msg.width, msg.point_step), dtype=np.uint8,
                                buffer=msg.data, strides=(msg.row_step, msg.point_step, 1))
        except (TypeError, ValueError) as exc:
            rospy.logwarn_throttle(5.0, "Invalid visualization point cloud: %s", exc)
            return

        if msg.height == 1:
            sampled = points[0, min(self.offset, count - 1)::self.stride]
        else:
            indices = np.arange(min(self.offset, count - 1), count, self.stride)
            sampled = points[indices // msg.width, indices % msg.width]

        cloud = PointCloud2(header=msg.header, height=1, width=len(sampled), fields=msg.fields,
                            is_bigendian=msg.is_bigendian, point_step=msg.point_step,
                            row_step=len(sampled) * msg.point_step, data=sampled.tobytes(),
                            is_dense=msg.is_dense)
        self.output.publish(cloud)
        self.last_stamp = stamp
        # Rotate the starting index so repeated scans do not discard the same points.
        self.offset = (self.offset + 1) % self.stride


if __name__ == "__main__":
    rospy.init_node("rviz_cloud_sample")
    RvizCloudSample()
    rospy.spin()
