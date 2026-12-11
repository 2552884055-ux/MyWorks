"""Capture four directional ROS caps with known per-sample measurement ages."""
import json
from pathlib import Path
import sys
from threading import Event
import time

import numpy as np
import rospy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Range
from std_msgs.msg import Float64MultiArray

NAMES = ("front", "rear", "left", "right")
NODE = "/tof_velocity_limiter"


def main(output):
    rospy.init_node("thesis_tof_sweep")
    ranges = [rospy.Publisher("/tof/" + name, Range, queue_size=1, tcp_nodelay=True)
              for name in NAMES]
    clock = rospy.Publisher("/clock", Clock, queue_size=1, tcp_nodelay=True)
    ready = Event()
    sample = []
    last_output = None
    target_time = rospy.Time()
    target_distance = None

    def record(msg):
        nonlocal last_output
        last_output = (rospy.Time.now().to_sec(), msg.data)
        if (len(msg.data) == 8 and rospy.Time.now() == target_time and
                all(distance == target_distance for distance in msg.data[::2])):
            sample[:] = msg.data
            ready.set()

    sub = rospy.Subscriber(NODE + "/directional_range_speed", Float64MultiArray,
                           record, queue_size=1, tcp_nodelay=True)
    deadline = time.monotonic() + 5
    while not all(pub.get_num_connections() for pub in ranges) or not sub.get_num_connections():
        if time.monotonic() >= deadline:
            raise RuntimeError("Missing ToF node connections")
        clock.publish(Clock(rospy.Time(20)))
        time.sleep(.05)

    settings = {key: rospy.get_param(NODE + "/" + key) for key in (
        "max_horizontal_speed", "stop_distance", "range_timeout",
        "braking_deceleration", "braking_delay", "max_horizontal_acceleration")}
    for i in range(8):
        clock.publish(Clock(rospy.Time(20) + rospy.Duration.from_sec(.04 * i)))
        time.sleep(.04)

    rows = []
    for i, distance in enumerate(np.linspace(2.0, 0.1, 241, dtype=np.float32)):
        target_time = rospy.Time(20) + rospy.Duration(0, 40_000_000 * (i + 8))
        target_distance = float(distance)
        ready.clear()
        # Publish the uniquely identifiable range before stepping time. Keep the
        # clock frozen until the controller returns the four values for this step.
        stamp = []
        for j, pub in enumerate(ranges):
            age_ms = 25 + 5 * ((i + 3*j) % 8)
            msg = Range()
            msg.header.stamp = target_time - rospy.Duration(0, age_ms * 1_000_000)
            msg.min_range, msg.max_range = .03, 2.
            msg.radiation_type = Range.INFRARED
            msg.range = target_distance
            stamp.append(msg.header.stamp)
            pub.publish(msg)
        time.sleep(.012)
        clock.publish(Clock(target_time))
        if not ready.wait(2):
            raise RuntimeError(f"No matching output at step {i}, range {distance:.6f} m. Last output: {last_output}")
        ages = [(target_time - value).to_sec() for value in stamp]
        rows.append([target_time.to_sec(), *sample, *ages])
    sub.unregister()
    np.save(output, np.asarray(rows))
    output.with_name("parameters.json").write_text(json.dumps(settings, indent=2) + "\n")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
