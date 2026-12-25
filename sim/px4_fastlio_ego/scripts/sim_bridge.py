#!/usr/bin/env python3
"""
Simulation bridge for PX4 SITL + Gazebo + FAST-LIO2 + EGO-Planner:
  1. /sim/lidar_pc (sensor_msgs/PointCloud from Gazebo block_laser)
       -> /livox/lidar (livox_ros_driver2/CustomMsg)
  2. /sim/imu (sensor_msgs/Imu in m/s^2)
       -> /livox/imu (sensor_msgs/Imu in g units, matching Mid-360 driver)
  3. /body_odometry (nav_msgs/Odometry from body_kinematics in horizontal planning_map)
       -> /mavros/vision_pose/pose (geometry_msgs/PoseStamped for PX4 EKF2)
"""
import math
import rospy
from geometry_msgs.msg import PoseStamped
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud

G_ACC = 9.80665


class SimBridge:
    def __init__(self):
        self.pub_lidar = rospy.Publisher("/livox/lidar", CustomMsg, queue_size=5)
        self.pub_imu = rospy.Publisher("/livox/imu", Imu, queue_size=50)
        self.pub_vision = rospy.Publisher("/mavros/vision_pose/pose", PoseStamped, queue_size=10)

        rospy.Subscriber("/sim/lidar_pc", PointCloud, self.cb_lidar, queue_size=2)
        rospy.Subscriber("/sim/imu", Imu, self.cb_imu, queue_size=50)
        rospy.Subscriber("/body_odometry", Odometry, self.cb_odom, queue_size=10)
        rospy.loginfo("[sim_bridge] Started: /sim/lidar_pc -> /livox/lidar, /sim/imu -> /livox/imu, /body_odometry -> /mavros/vision_pose/pose")

    def cb_imu(self, msg: Imu):
        out = Imu()
        out.header = msg.header
        out.header.frame_id = "livox_frame"
        out.orientation = msg.orientation
        out.angular_velocity = msg.angular_velocity
        # Mid-360 Livox driver publishes linear_acceleration in units of g
        out.linear_acceleration.x = msg.linear_acceleration.x / G_ACC
        out.linear_acceleration.y = msg.linear_acceleration.y / G_ACC
        out.linear_acceleration.z = msg.linear_acceleration.z / G_ACC
        self.pub_imu.publish(out)

    def cb_lidar(self, msg: PointCloud):
        out = CustomMsg()
        out.header = msg.header
        out.header.frame_id = "livox_frame"
        out.timebase = msg.header.stamp.to_nsec()
        out.lidar_id = 1
        pts = []
        n = len(msg.points)
        dt_ns = int(1e8 / max(1, n))  # spread across 100 ms scan
        for i, p in enumerate(msg.points):
            if not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)):
                continue
            r2 = p.x * p.x + p.y * p.y + p.z * p.z
            if r2 < 0.16 or r2 > 1200.0:
                continue
            cp = CustomPoint()
            cp.offset_time = i * dt_ns
            cp.x = p.x
            cp.y = p.y
            cp.z = p.z
            cp.reflectivity = 100
            cp.tag = 0
            cp.line = i % 4
            pts.append(cp)
        out.point_num = len(pts)
        out.points = pts
        self.pub_lidar.publish(out)

    def cb_odom(self, msg: Odometry):
        ps = PoseStamped()
        ps.header.stamp = msg.header.stamp
        ps.header.frame_id = "map"
        ps.pose = msg.pose.pose
        self.pub_vision.publish(ps)


if __name__ == "__main__":
    rospy.init_node("sim_bridge")
    SimBridge()
    rospy.spin()
