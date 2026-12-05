"""Send four tagged synthetic ranges and then interrupt all four publishers."""
import rospy
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.msg import Range
from std_msgs.msg import String


def main():
    rospy.init_node("thesis_tof_feed")
    start = []
    directions = ("front", "rear", "left", "right")
    pubs = [rospy.Publisher("/tof/"+name, Range, queue_size=2) for name in directions]
    phases = rospy.Publisher("/thesis/tof_phase",String,queue_size=2,latch=True)

    def command(msg):
        if not start and msg.trajectory_flag:
            start.append(rospy.Time.now())

    sub = rospy.Subscriber("/position_cmd",PositionCommand,command)
    rate = rospy.Rate(50)
    prev = None
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        elapsed = (now-start[0]).to_sec() if start else -1.
        phase = "blocked" if 1.5 <= elapsed < 2.6 else "dropout" if 3.8 <= elapsed < 4.7 else "clear"
        if elapsed >= 5.4:
            phases.publish("done")
            break
        if phase != prev:
            phases.publish(phase)
            prev = phase
        if phase != "dropout":
            for i,pub in enumerate(pubs):
                msg=Range()
                msg.header.stamp=now
                msg.header.frame_id="tof_"+directions[i]
                msg.radiation_type=Range.INFRARED
                msg.min_range,msg.max_range=.03,2.
                msg.range=.25 if phase=="blocked" else 1.5
                pub.publish(msg)
        rate.sleep()
    sub.unregister()


if __name__=="__main__":
    main()
