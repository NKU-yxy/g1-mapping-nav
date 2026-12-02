#!/usr/bin/env python3
"""Send one goal to the bridge: python3 send_goal.py X Y [YAW_DEG]   (map frame)
       python3 send_goal.py cancel"""
import math
import sys

import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty

rospy.init_node("hiking_nav_send_goal", anonymous=True)
if len(sys.argv) == 2 and sys.argv[1] == "cancel":
    pub = rospy.Publisher("/hiking_nav/cancel", Empty, queue_size=1, latch=True)
    rospy.sleep(0.5)
    pub.publish(Empty())
else:
    if len(sys.argv) not in (3, 4):
        sys.exit(__doc__)
    x, y = float(sys.argv[1]), float(sys.argv[2])
    msg = PoseStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = rospy.Time.now()
    msg.pose.position.x, msg.pose.position.y = x, y
    if len(sys.argv) == 4:
        yaw = math.radians(float(sys.argv[3]))
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    # else: all-zero quaternion = "no final heading"
    pub = rospy.Publisher("/hiking_nav/goal", PoseStamped, queue_size=1, latch=True)
    rospy.sleep(0.5)
    pub.publish(msg)
rospy.sleep(0.5)
print("sent", sys.argv[1:])
