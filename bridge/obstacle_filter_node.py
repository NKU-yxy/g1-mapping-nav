#!/usr/bin/env python3
"""ROS1 node around obstacle_filter.py: /body_cloud + TF -> /scan (base_link).

/body_cloud is the motion-compensated cloud of the localizer (every third point), stamped with
the same time as its TF. The raw cloud behind /base_link_cloud would smear the floor by several
centimetres per metre while the torso rocks.

Fails closed: without a cloud, enough points in it, a TF or an upright pose nothing is published,
/scan goes stale within 0.5 s and the bridge holds zero speed.
/obstacle_filter/status (JSON, 1 Hz): floor fit/held/default and its age (the bridge holds zero
on a plan leg when it is too old), measured lidar height, counts, CPU.
/obstacle_filter/forget (std_msgs/Empty): drop the remembered low boxes, after somebody looked.
Started by wk_hiking_nav.launch; height_filter:=false uses the plain body-frame band instead.
"""
import os
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ.setdefault(_v, "1")             # the Hiking author needs the cores
import json
import time

import numpy as np
import rospy
import tf2_ros
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Empty, String

from obstacle_filter import (ANGLE_INCREMENT, ANGLE_MAX, ANGLE_MIN, RANGE_MAX, RANGE_MIN,
                             FilterParams, ObstacleFilter)


def cloud_xyz(msg):
    """(N, 3) from a PointCloud2 with float32 x, y, z."""
    offset = {f.name: f.offset for f in msg.fields if f.datatype == 7}
    if msg.is_bigendian or not all(k in offset for k in "xyz"):
        raise ValueError("cloud needs little-endian float32 x, y, z")
    dtype = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                      "offsets": [offset[k] for k in "xyz"], "itemsize": msg.point_step})
    a = np.frombuffer(msg.data, dtype=dtype, count=msg.width * msg.height)
    return np.column_stack((a["x"], a["y"], a["z"]))


def matrix(tr):
    q, t = tr.transform.rotation, tr.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    return (np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]),
            np.array([t.x, t.y, t.z]))


class Node(object):
    def __init__(self):
        g = rospy.get_param
        self.map_frame, self.base_frame = g("~map_frame", "map"), g("~base_frame", "base_link")
        self.filter = ObstacleFilter(FilterParams(**g("~filter", {})))
        self.tf = tf2_ros.Buffer(rospy.Duration(5.0))
        self.listener = tf2_ros.TransformListener(self.tf)
        self.scan_pub = rospy.Publisher("/scan", LaserScan, queue_size=1)
        self.status_pub = rospy.Publisher("/obstacle_filter/status", String, queue_size=1, latch=True)
        self.status_at, self.dropped, self.worst_ms = 0.0, 0, 0.0
        self.forget = False
        rospy.Subscriber("/obstacle_filter/forget", Empty, self.on_forget, queue_size=1)
        # A large buffer: with the default 64 KB and queue_size=1 rospy hands out old clouds.
        rospy.Subscriber("/body_cloud", PointCloud2, self.on_cloud, queue_size=1, buff_size=1 << 24)

    def on_forget(self, _msg):
        self.forget = True                     # done in on_cloud: callbacks run in their own threads

    def on_cloud(self, msg):
        began = time.monotonic()
        if self.forget:
            self.forget = False
            self.filter.forget()
            rospy.logwarn("obstacle_filter: remembered low obstacles dropped on request")
        try:
            to_base, shift = matrix(self.tf.lookup_transform(
                self.base_frame, msg.header.frame_id, rospy.Time(0)))          # static
            R, t = matrix(self.tf.lookup_transform(
                self.map_frame, self.base_frame, msg.header.stamp, rospy.Duration(0.05)))
            out = self.filter.update(began, cloud_xyz(msg) @ to_base.T + shift, R, t)
        except (tf2_ros.TransformException, ValueError) as exc:
            self.dropped += 1
            rospy.logwarn_throttle(5.0, "obstacle_filter: cloud dropped (%d so far): %s" % (self.dropped, exc))
            return
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = self.base_frame, msg.header.stamp
        scan.angle_min, scan.angle_max, scan.angle_increment = ANGLE_MIN, ANGLE_MAX, ANGLE_INCREMENT
        scan.scan_time, scan.range_min, scan.range_max = 0.1, RANGE_MIN, RANGE_MAX
        scan.ranges = out.ranges.tolist()
        self.scan_pub.publish(scan)
        now = time.monotonic()
        self.worst_ms = max(self.worst_ms, 1000.0 * (now - began))
        if now - self.status_at >= 1.0:
            self.status_pub.publish(String(data=json.dumps(dict(
                out.status, dropped=self.dropped, worst_ms=round(self.worst_ms, 1)))))
            self.status_at, self.worst_ms = now, 0.0


if __name__ == "__main__":
    rospy.init_node("obstacle_filter")
    Node()
    rospy.spin()
