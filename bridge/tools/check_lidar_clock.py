#!/usr/bin/env python3
"""Read-only: is the MID-360 clock the same as the PC2 clock?

    source /opt/ros/noetic/setup.bash && python3 check_lidar_clock.py   (WK running)

Prints PC2 time minus /livox/imu header time for 50 messages. The livox driver
stamps messages with the lidar's own clock (lddc.cpp: pkg.base_time). If the
median is beyond +-0.5 s the costmaps reject robot poses (transform_tolerance)
and the bridge refuses to move (why = tf_clock_offset).
"""
import statistics
import time

import rospy
from sensor_msgs.msg import Imu

offsets = []


def on_imu(msg):
    offsets.append(time.time() - msg.header.stamp.to_sec())


rospy.init_node("check_lidar_clock", anonymous=True)
rospy.Subscriber("/livox/imu", Imu, on_imu, queue_size=100)
deadline = time.time() + 10.0
while len(offsets) < 50 and time.time() < deadline and not rospy.is_shutdown():
    time.sleep(0.05)
if not offsets:
    raise SystemExit("no /livox/imu messages in 10 s")
med = statistics.median(offsets)
print("messages %d  PC2 - lidar: median %.3f s  min %.3f  max %.3f" % (len(offsets), med, min(offsets), max(offsets)))
print("OK: clocks agree" if abs(med) <= 0.5 else
      "MISMATCH: lidar not time-synced to PC2 (PTP / driver timestamp setting needed)")
