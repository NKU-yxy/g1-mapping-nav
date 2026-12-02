#!/usr/bin/env python3
"""Publish an experimental floor-filtered scan on dedicated observation topics."""
from copy import copy
import base64
import json
import math
import threading
import time

import numpy as np


SCAN_TOPIC = "/ground_filter_shadow/scan"
STATUS_TOPIC = "/ground_filter_shadow/status"
CLOUD_TTL = 0.5
ICP_TTL = 2.5
TF_TIMEOUT = 0.08


def cloud_xyz(msg):
    """Read float XYZ with each field's offset, byte order, and row padding."""
    endian = ">" if msg.is_bigendian else "<"
    fields = {field.name: field for field in msg.fields}
    formats = {7: "f4", 8: "f8"}  # sensor_msgs/PointField FLOAT32 and FLOAT64
    if (msg.width < 1 or msg.height < 1 or msg.point_step < 1
            or msg.row_step < msg.width * msg.point_step
            or len(msg.data) != msg.height * msg.row_step):
        raise ValueError("bad_cloud_layout")
    coords = []
    for name in ("x", "y", "z"):
        field = fields.get(name)
        if field is None or field.count != 1 or field.datatype not in formats:
            raise ValueError("bad_cloud_fields")
        dtype = np.dtype(endian + formats[field.datatype])
        if field.offset < 0 or field.offset + dtype.itemsize > msg.point_step:
            raise ValueError("bad_field_offset")
        values = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                            offset=field.offset, strides=(msg.row_step, msg.point_step))
        coords.append(values)
    xyz = np.stack(coords, axis=-1).reshape(-1, 3)
    finite = np.isfinite(xyz).all(axis=1)
    if not finite.any():
        raise ValueError("no_finite_points")
    return xyz if finite.all() else xyz[finite]


def map_pose(transform):
    q = transform.rotation
    quat = np.array([q.x, q.y, q.z, q.w], dtype=np.float64)
    t = transform.translation
    translation = np.array([t.x, t.y, t.z], dtype=np.float64)
    norm = np.linalg.norm(quat)
    if not np.isfinite(translation).all() or not np.isfinite(norm) or abs(norm - 1) > 0.01:
        raise ValueError("invalid_tf_pose")
    x, y, z, w = quat / norm
    rotation = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])
    if rotation[2, 2] <= 0:
        raise ValueError("base_not_upright")
    return rotation, translation


def check_age(stamp, now):
    if stamp <= 0 or now <= 0 or not math.isfinite(stamp + now):
        raise ValueError("invalid_cloud_stamp")
    if now - stamp > CLOUD_TTL:
        raise ValueError("stale_cloud")
    if now < stamp - 0.03:
        raise ValueError("future_cloud")


def pack_cloud(xyz, rotation, translation, result):
    # Fixed-size sensor samples and centimetre coordinates keep the desktop stream bounded.
    roi = np.flatnonzero(np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz,axis=1) <= 15.))
    if not len(roi):
        return ''
    _, unique = np.unique(np.floor(xyz[roi]/.08).astype(np.int32),axis=0,return_index=True)
    idx = roi[unique[::max(1,math.ceil(len(unique)/6000))]]
    world = xyz[idx] @ rotation.T  # centimetres relative to cloud3d_origin
    packed = np.empty((len(idx),4),dtype='<i2')
    packed[:,:3] = np.rint(world*100).astype('<i2')
    packed[:,3] = result.obstacle_mask[idx].astype(int) if result.valid else 0
    return base64.b64encode(packed.tobytes()).decode('ascii')


class Shadow:
    def __init__(self, ros, tf2, core, cloud_type, scan_type, status_type, view_sink=None, navigation=False):
        self.ros, self.core = ros, core
        self.scan_type = scan_type
        self.view_sink = view_sink
        self.navigation = navigation
        if navigation:
            from planning_scan import SCAN, CLEARING, HIGH, STATUS
            if view_sink is None or any(ros.remap_name(t) != t for t in (SCAN, CLEARING, HIGH, STATUS)):
                raise ValueError("invalid navigation publisher configuration")
            self.nav_scan = ros.Publisher(SCAN, scan_type, queue_size=1)
            self.nav_high = ros.Publisher(HIGH, scan_type, queue_size=1)
            self.nav_clear = ros.Publisher(CLEARING, scan_type, queue_size=1)
            self.nav_status = ros.Publisher(STATUS, status_type, queue_size=1)
        if view_sink is not None:
            from far_floor_preview import FarFloor
            self.far_floor = FarFloor()
        self.buffer = tf2.Buffer(cache_time=ros.Duration(3))
        self.listener = tf2.TransformListener(self.buffer)
        self.lock = threading.RLock()
        self.processing = threading.Lock()
        self.icp_at = None
        self.icp_ok = False
        self.last_attempt = None
        self.last_cloud_at = None
        self.last_scan_at = None
        self.last_stamp = 0.0
        self.last_reason = "starting"
        self.done = threading.Event()
        if view_sink is None:
            if any(ros.remap_name(name) != name for name in (SCAN_TOPIC, STATUS_TOPIC)):
                raise ValueError("shadow_output_remap_refused")
            self.status_pub = ros.Publisher(STATUS_TOPIC, status_type, queue_size=1)
            self.scan_pub = ros.Publisher(SCAN_TOPIC, scan_type, queue_size=1)
        self.icp_sub = ros.Subscriber("/localizer/icp_status", status_type, self.icp, queue_size=1)
        self.cloud_sub = ros.Subscriber("/base_link_cloud", cloud_type, self.cloud,
                                        queue_size=1, buff_size=8 * 1024 * 1024)
        ros.on_shutdown(self.done.set)
        threading.Thread(target=self.watchdog, daemon=True).start()

    def status(self, valid, reason, **details):
        self.last_reason = reason
        if self.navigation:
            self.nav_status.publish(json.dumps(dict(valid=valid, reason=reason,
                                                    cloud_stamp=details.get('cloud_stamp'))))
        if self.view_sink is not None:
            self.view_sink(dict(valid=valid, reason=reason, **details))
            return
        self.status_pub.publish(json.dumps(dict(valid=valid, reason=reason,
                                               stamp=self.ros.Time.now().to_sec(), **details),
                                           allow_nan=False))

    def icp(self, msg):
        try:
            report = json.loads(msg.data)
            correction = float(report["corr_m"])
            attempt = report["attempts"]
            ok = (report["ok"] is True and report.get("kind") == "track" and
                  isinstance(attempt, int) and attempt >= 0 and
                  math.isfinite(correction) and 0 <= correction <= .10)
        except (ValueError, TypeError, KeyError, AttributeError):
            ok, attempt = False, None
        with self.lock:
            if not ok:
                self.icp_ok = False
                self.status(False, "icp_not_tracking_or_jump")
            elif self.last_attempt is None or attempt > self.last_attempt:
                self.icp_at = time.monotonic()
                self.icp_ok = True
            elif attempt < self.last_attempt:
                self.icp_ok = False
                self.status(False, "icp_sequence_reset")
            if isinstance(attempt, int):
                self.last_attempt = attempt

    def check_icp(self, now):
        if not self.icp_ok:
            raise ValueError("icp_not_tracking")
        if now - self.icp_at > ICP_TTL:
            raise ValueError("stale_icp")

    def watchdog(self):
        # Wall clock also detects a stalled ROS clock or dropped cloud publisher.
        while not self.done.wait(0.25):
            with self.lock:
                now = time.monotonic()
                try:
                    if self.last_cloud_at is None or now - self.last_cloud_at > CLOUD_TTL:
                        raise ValueError("cloud_timeout")
                    self.check_icp(now)
                    if self.last_scan_at is None or now - self.last_scan_at > CLOUD_TTL:
                        raise ValueError(self.last_reason if self.last_reason != "ok" else "scan_timeout")
                except ValueError as exc:
                    self.status(False, str(exc))

    def cloud(self, msg):
        # A slow frame is discarded at the publish-time age gate. Never queue
        # another fit behind the current one if ROS has multiple publishers.
        if not self.processing.acquire(False):
            return
        stamp = msg.header.stamp.to_sec()
        try:
            with self.lock:
                self.last_cloud_at = time.monotonic()
                self.check_icp(self.last_cloud_at)
            check_age(stamp, self.ros.Time.now().to_sec())
            if msg.header.frame_id.lstrip("/") != "base_link":
                raise ValueError("unexpected_cloud_frame")
            if stamp <= self.last_stamp:
                raise ValueError("nonincreasing_cloud_stamp")
            self.last_stamp = stamp
            try:
                tf = self.buffer.lookup_transform("map", "base_link", msg.header.stamp,
                                                  self.ros.Duration(TF_TIMEOUT))
            except Exception as exc:
                raise ValueError("tf_" + type(exc).__name__) from exc
            if (tf.header.frame_id.lstrip("/") != "map" or tf.child_frame_id.lstrip("/") != "base_link"
                    or abs(tf.header.stamp.to_sec() - stamp) > 0.001):
                raise ValueError("tf_frame_or_stamp_mismatch")
            rotation, translation = map_pose(tf.transform)
            xyz = cloud_xyz(msg)
            if self.view_sink is None:
                result = self.core.filter_frame(xyz, rotation, translation)
            else:
                if self.navigation:
                    # Fit all sides so obstacles and floor behind the robot remain distinguishable.
                    result = self.core.filter_frame(xyz, rotation, translation)
                else:
                    result = self.core.filter_frame(xyz, rotation, translation, front_preview=True)
                if result.valid:
                    self.far_floor.update(xyz,rotation,translation,stamp,result)
                else:
                    self.far_floor.clear()
                cloud3d = pack_cloud(xyz,rotation,translation,result)
            if not result.valid:
                if self.view_sink is not None:
                    with self.lock:
                        self.check_icp(time.monotonic())
                        check_age(stamp,self.ros.Time.now().to_sec())
                        self.status(False,str(result.reason),cloud_stamp=stamp,cloud3d=cloud3d,cloud3d_origin=translation.tolist())
                    return
                raise ValueError(str(result.reason))
            mask = np.asarray(result.ground_mask)
            obstacles = np.asarray(result.obstacle_mask)
            coeff = np.asarray(result.floor_coeff, dtype=float)
            if (mask.dtype != np.bool_ or mask.shape != (len(xyz),)
                    or obstacles.dtype != np.bool_ or obstacles.shape != mask.shape
                    or (obstacles & mask).any() or coeff.shape != (3,) or not np.isfinite(coeff).all()):
                raise ValueError("invalid_filter_output")
            ranges = np.asarray(self.core.project_scan(xyz, obstacles))
            scan = self.scan_type()
            scan.header.frame_id = "base_link"
            scan.header.stamp = msg.header.stamp
            scan.angle_min, scan.angle_max = self.core.ANGLE_MIN, self.core.ANGLE_MAX
            scan.angle_increment, scan.scan_time = self.core.ANGLE_INCREMENT, self.core.SCAN_TIME
            scan.range_min, scan.range_max = self.core.RANGE_MIN, self.core.RANGE_MAX
            expected = math.ceil((scan.angle_max - scan.angle_min) / scan.angle_increment)
            hits = np.isfinite(ranges)
            if (ranges.shape != (expected,) or not hits.any() or np.isnan(ranges).any()
                    or np.isneginf(ranges).any() or (ranges[hits] < scan.range_min).any()
                    or (ranges[hits] > scan.range_max).any()):
                raise ValueError("invalid_or_empty_scan")
            scan.ranges = ranges.tolist()
            if self.navigation:
                from planning_scan import planning_rays
                high, clearing = planning_rays(xyz, mask, obstacles, ranges)
                high_scan, clearing_scan = copy(scan), copy(scan)
                high_scan.ranges, clearing_scan.ranges = high.tolist(), clearing.tolist()
            with self.lock:
                now = time.monotonic()
                self.check_icp(now)
                check_age(stamp, self.ros.Time.now().to_sec())
                if now - self.last_cloud_at > CLOUD_TTL:
                    raise ValueError("processing_timeout")
                if self.navigation:
                    self.nav_scan.publish(scan)
                    self.nav_clear.publish(clearing_scan)
                    self.nav_high.publish(high_scan)
                display = {}
                if self.view_sink is None:
                    self.scan_pub.publish(scan)
                else:
                    visible = hits & (ranges <= 12.)
                    angles = scan.angle_min + np.flatnonzero(visible)*scan.angle_increment
                    xy = np.column_stack((ranges[visible]*np.cos(angles), ranges[visible]*np.sin(angles)))
                    display = dict(cloud3d=cloud3d, cloud3d_origin=translation.tolist(), scan=np.round(xy, 3).tolist(), pose=[float(translation[0]), float(translation[1]),
                                   math.atan2(rotation[1, 0], rotation[0, 0])])

                self.last_scan_at = now
                self.status(True, "ok", cloud_stamp=stamp, points=len(xyz), ground=int(mask.sum()),
                            hits=int(hits.sum()), floor_coeff=coeff.tolist(),
                            processing_ms=round(1000 * (now-self.last_cloud_at), 2), **display)
        except Exception as exc:
            reason = str(exc) if isinstance(exc, ValueError) else type(exc).__name__
            with self.lock:
                self.status(False, reason, cloud_stamp=stamp if math.isfinite(stamp) else None)
            self.ros.logwarn_throttle(5.0, "ground filter shadow: %s" % exc)
        finally:
            self.processing.release()


def main():
    import rospy
    import tf2_ros
    from sensor_msgs.msg import LaserScan, PointCloud2
    from std_msgs.msg import String
    import ground_filter
    rospy.init_node("ground_scan_shadow")
    node = Shadow(rospy, tf2_ros, ground_filter, PointCloud2, LaserScan, String)
    rospy.spin()


if __name__ == "__main__":
    main()
