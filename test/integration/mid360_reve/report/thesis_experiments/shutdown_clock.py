"""Keep simulated time advancing briefly on graceful timing-run shutdown."""
import time
import rospy
from rosgraph_msgs.msg import Clock
rospy.init_node("thesis_shutdown_clock", disable_signals=True)
pub=rospy.Publisher("/clock",Clock,queue_size=1)
started=time.monotonic()
while time.monotonic()-started<5 and not rospy.is_shutdown():
    pub.publish(Clock(rospy.Time.from_sec(1900000000+time.monotonic()-started)))
    time.sleep(.03)
