"""Inject a 2.0-to-0.1 m sweep into the four real ROS limiter inputs."""
from threading import Lock
import sys
import time
import numpy as np
import rospy
from geometry_msgs.msg import TwistStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Range
from std_msgs.msg import Float64MultiArray

rospy.init_node("thesis_tof_sweep")
names = ("front","rear","left","right")
ranges = [rospy.Publisher("/tof/"+name,Range,queue_size=1) for name in names]
clock = rospy.Publisher("/clock",Clock,queue_size=1)
commands = rospy.Publisher("/thesis/tof_cmd",TwistStamped,queue_size=1)
rows = []
lock = Lock()

def record(msg):
    with lock:
        rows.append([rospy.Time.now().to_sec(),*msg.data])

sub = rospy.Subscriber("/tof_velocity_limiter/directional_range_speed",Float64MultiArray,record)
deadline = time.monotonic()+5
while not all(p.get_num_connections() for p in ranges) or not sub.get_num_connections():
    if time.monotonic()>deadline:
        raise RuntimeError("Missing ToF node connections")
    clock.publish(Clock(rospy.Time(20)))
    time.sleep(.05)
for i in range(420):
    stamp=rospy.Time(20)+rospy.Duration.from_sec(i*.02)
    clock.publish(Clock(stamp))
    d = max(.1, 2. - 1.9*max(0, i-30)/350)
    for pub in ranges:
        msg=Range()
        msg.header.stamp=stamp
        msg.min_range,msg.max_range=.03,2.
        msg.radiation_type=Range.INFRARED
        msg.range=d
        pub.publish(msg)
    cmd=TwistStamped()
    cmd.header.stamp,cmd.header.frame_id=stamp,"base_link"
    cmd.twist.linear.x=.4
    commands.publish(cmd)
    time.sleep(.02)
sub.unregister()
assert len(rows)>100
np.save(sys.argv[1],np.asarray(rows))
