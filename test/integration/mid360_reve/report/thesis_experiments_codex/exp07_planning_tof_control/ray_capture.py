"""Sample occupancy and EGO on the return leg of the actual tunnel replay."""
import sys
import time
import numpy as np
import rospy
from ego_planner.msg import Bspline
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.msg import PointCloud2

rospy.init_node("thesis_ray_capture")
grid, scan_t, poses, cmds, knots = [], [], [], [], []
origin = 1796132165.2142897
goals = rospy.Publisher("/planning/local_goal",PoseStamped,queue_size=1)
sent = []


def occupancy(msg):
    t = rospy.Time.now().to_sec()-origin
    if not 107 <= t <= 148 or (scan_t and t-scan_t[-1] < .2):
        return
    offsets={f.name:f.offset for f in msg.fields}
    endian=">f4" if msg.is_bigendian else "<f4"
    points=np.column_stack([np.ndarray((msg.width,),dtype=endian,buffer=msg.data,
                                        offset=offsets[k],strides=(msg.point_step,)) for k in "xyz"]) if msg.width else np.empty((0,3))
    scan_t.append(t)
    grid.append(points)


def odom(msg):
    t=msg.header.stamp.to_sec()-origin
    p=msg.pose.pose.position
    poses.append([t,p.x,p.y,p.z])
    targets=(113,126,136)
    if len(sent)<len(targets) and t>=targets[len(sent)]:
        goal=PoseStamped()
        goal.header=msg.header
        goal.pose.position=Point(p.x-6.,p.y,p.z)
        goal.pose.orientation.w=1.
        if goals.get_num_connections():
            goals.publish(goal)
            sent.append([t,goal.pose.position.x,p.y,p.z])


def command(msg):
    t=msg.header.stamp.to_sec()-origin
    p=msg.position
    cmds.append([t,p.x,p.y,p.z])


def spline(msg):
    knots.append([rospy.Time.now().to_sec()-origin,len(msg.pos_pts)])

subs=[rospy.Subscriber("/grid_map/occupancy",PointCloud2,occupancy,queue_size=1,buff_size=12*1024*1024),
      rospy.Subscriber("/body_odometry",Odometry,odom,queue_size=10),
      rospy.Subscriber("/position_cmd",PositionCommand,command,queue_size=20),
      rospy.Subscriber("/planning/bspline",Bspline,spline,queue_size=10)]
deadline=time.monotonic()+195
while time.monotonic()<deadline and (not poses or poses[-1][0]<149):
    time.sleep(.15)
for sub in subs:
    sub.unregister()
assert len(grid)>15 and len(sent)==3,(len(grid),len(sent))
np.savez(sys.argv[1],grid_t=np.array(scan_t),grid_sizes=np.array([len(x) for x in grid]),
         grid_points=np.concatenate(grid),odometry=np.array(poses),commands=np.asarray(cmds).reshape(-1,4),
         goals=np.array(sent),splines=np.asarray(knots).reshape(-1,2))
