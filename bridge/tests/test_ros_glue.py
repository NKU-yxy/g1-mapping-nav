"""obstacle_filter_node.py and the bridge's scan log with stub ROS modules; config checks."""
import json
import math
from pathlib import Path
import struct
import sys
import types
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "tests"))


class Msg(object):
    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):                  # nested fields appear on first use
        if name.startswith("__"):
            raise AttributeError(name)
        value = Msg()
        self.__dict__[name] = value
        return value


class Publisher(object):
    sent = {}

    def __init__(self, topic, _type, **_kw):
        self.topic = topic

    def publish(self, msg):
        self.sent.setdefault(self.topic, []).append(msg)


def stub(name, **attrs):
    mod = types.ModuleType(name)
    mod.__dict__.update(attrs)
    sys.modules[name] = mod


class TransformException(Exception):
    pass


stub("rospy", get_param=lambda _n, d=None: d, Publisher=Publisher, Subscriber=lambda *a, **k: None,
     Duration=float, Time=float, logwarn=lambda *a: None, logwarn_throttle=lambda *a: None)
stub("tf2_ros", TransformException=TransformException, Buffer=lambda *_a: None, TransformListener=lambda *_a: None)
for pkg, names in (("sensor_msgs", ["LaserScan", "PointCloud2"]), ("std_msgs", ["String", "Empty"]),
                   ("geometry_msgs", ["PoseStamped", "Twist"]), ("nav_msgs", ["Path"])):
    stub(pkg)
    stub(pkg + ".msg", **{n: Msg for n in names})
stub("nav_msgs.srv", GetPlan=Msg, GetPlanRequest=Msg)

import obstacle_filter_node as node_mod  # noqa: E402
import wk_hiking_bridge as bridge_mod  # noqa: E402
from test_obstacle_filter import PERSON, World, nearest  # noqa: E402


def tf(R, t):
    """Rotation matrix -> TransformStamped (w > 0 or a half turn about x)."""
    w = math.sqrt(max(0.0, 1.0 + np.trace(R))) / 2
    q = (1.0, 0.0, 0.0, 0.0) if w < 1e-6 else (
        (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w)
    return Msg(transform=Msg(rotation=Msg(x=q[0], y=q[1], z=q[2], w=q[3]),
                             translation=Msg(x=t[0], y=t[1], z=t[2])))


def cloud(xyz, stamp):
    """Like pcl::toROSMsg of PointXYZINormal: 48-byte points with padding."""
    data = b"".join(struct.pack("<3f36x", *p) for p in xyz)
    return Msg(header=Msg(frame_id="body", stamp=stamp), is_bigendian=False, point_step=48,
               width=len(xyz), height=1, data=data,
               fields=[Msg(name=n, offset=4 * k, datatype=7) for k, n in enumerate("xyz")])


class NodeTests(unittest.TestCase):
    FLIP = np.diag([1.0, -1.0, -1.0])             # body (inverted lidar) <-> base_link

    def setUp(self):
        Publisher.sent.clear()
        self.node = node_mod.Node()
        self.pose = (np.eye(3), np.zeros(3))
        self.fail_tf = False
        outer = self

        class Buffer(object):
            def lookup_transform(self, target, source, _stamp, _timeout=None):
                if outer.fail_tf:
                    raise TransformException("extrapolation")
                return tf(outer.FLIP, (0, 0, 0)) if source == "body" else tf(*outer.pose)
        self.node.tf = Buffer()

    def feed(self, world, n=4, **pose):
        for k in range(n):
            xyz, R, t = world.cloud(**pose)
            self.pose = (R, t)
            self.node.on_cloud(cloud(xyz @ self.FLIP, 100.0 + 0.1 * k))

    def test_person_seen_by_a_leaning_turned_robot(self):
        self.feed(World([PERSON]), pitch=math.radians(6), yaw=math.radians(20))
        scan = Publisher.sent["/scan"][-1]
        self.assertEqual((scan.header.frame_id, scan.header.stamp), ("base_link", 100.3))
        self.assertEqual(len(scan.ranges), 898)
        hits = np.array([(r, scan.angle_min + (k + .5) * scan.angle_increment)
                         for k, r in enumerate(scan.ranges) if r < 2.5])
        self.assertAlmostEqual(hits[:, 0].min(), 1.9, delta=0.12)
        self.assertAlmostEqual(math.degrees(hits[:, 1].mean()), -20, delta=3)
        status = json.loads(Publisher.sent["/obstacle_filter/status"][0].data)
        self.assertIn("lidar_height_m", status)

    def test_no_transform_means_no_scan(self):
        self.fail_tf = True
        self.feed(World())
        self.assertNotIn("/scan", Publisher.sent)
        self.assertEqual(self.node.dropped, 4)

    def test_an_empty_or_starved_cloud_means_no_scan(self):
        self.feed(World())
        before = len(Publisher.sent["/scan"])
        for n in (0, 1, 300):
            self.node.on_cloud(cloud(World().cloud()[0][:n], 101.0))
        self.assertEqual(len(Publisher.sent["/scan"]), before)
        self.assertEqual(self.node.dropped, 3)

    def test_forget_request_is_done_with_the_next_cloud(self):
        self.feed(World())
        mid = self.node.filter.n // 2
        self.node.filter.mem[mid + 5, mid] = True          # 0.5 m ahead, out of view
        self.feed(World(), n=1)
        self.assertTrue(self.node.filter.mem.any())
        self.node.on_forget(None)
        self.feed(World(), n=1)
        self.assertFalse(self.node.filter.mem.any())

    def test_upside_down_means_no_scan(self):
        self.node.on_cloud(cloud(World().cloud()[0], 1.0)) # sanity: accepted
        self.pose = (np.diag([1.0, -1.0, -1.0]), np.zeros(3))
        before = len(Publisher.sent.get("/scan", []))
        self.node.on_cloud(cloud(World().cloud()[0], 2.0))
        self.assertEqual(len(Publisher.sent.get("/scan", [])), before)


class ScanLogTests(unittest.TestCase):
    def test_rate_and_block_start(self):
        b = bridge_mod.Bridge.__new__(bridge_mod.Bridge)
        b._scan_logged_at, b._scan_logged_block, b.filter_status = None, False, {"floor": "fit"}
        b.encoder, out = Msg(seq=7), []
        b._write = out.append
        pts = [(1.234, -0.5), (4.0, 0.0)]          # the second is beyond 3 m
        for k in range(40):                         # 2 s at 20 Hz; a block from 0.6 s on
            t = 0.05 * k
            b._log_scan(t, pts, t, (0, 0, 0), "straight", t >= 0.6, True)
        self.assertEqual(len(out), 5)               # 0, 0.5, 0.6 (block), 1.1, 1.6
        self.assertEqual(out[0]["xy_cm"], [123, -50])
        json.dumps(out, allow_nan=False)
        del out[:]
        for k in range(200):                        # 10 s without a goal
            b._log_scan(10 + 0.05 * k, pts, 10, None, "no_goal", True, False)
        self.assertLessEqual(len(out), 3)


class FloorAgeTests(unittest.TestCase):
    def test_only_a_live_filter_counts(self):
        b = bridge_mod.Bridge.__new__(bridge_mod.Bridge)
        b.filter_status = b.filter_status_at = None
        self.assertIsNone(b.floor_age(10.0))                   # plain scan (height_filter:=false)
        b._on_filter_status(Msg(data='{"floor": "held", "floor_age_s": 7.5}'))
        at = b.filter_status_at
        self.assertEqual(b.floor_age(at + 1.0), 7.5)
        self.assertIsNone(b.floor_age(at + 4.0))               # dead filter: scan_stale says so
        b._on_filter_status(Msg(data="not json"))
        self.assertEqual(b.floor_age(at + 1.0), 7.5)

    def test_health(self):
        h = bridge_mod.HealthMonitor()
        ok = (1.0, 0.05, 0.05, 0.1, True, 0.1)
        self.assertIsNone(h.check(*ok))
        self.assertIsNone(h.check(*ok, floor_age=4.9))
        self.assertEqual(h.check(*ok, floor_age=5.1), "floor_lost")


class ConfigTests(unittest.TestCase):
    def test_dijkstra_in_both_planners(self):
        cfg = [yaml.safe_load((HERE / "config" / n).read_text(encoding="utf-8"))
               for n in ("move_base_overrides.yaml", "static_planner.yaml")]
        found = [d[k]["use_dijkstra"] for d in cfg for k in d
                 if isinstance(d[k], dict) and "use_dijkstra" in d[k]]
        found += [d["use_dijkstra"] for d in cfg if "use_dijkstra" in d]
        self.assertEqual(found, [True, True])

    def test_exactly_one_source_of_scan(self):
        root = ET.parse(str(HERE / "launch" / "wk_hiking_nav.launch")).getroot()
        node = root.find("./node[@name='obstacle_filter']")
        self.assertEqual(node.get("if"), "$(arg height_filter)")
        self.assertIn("obstacle_filter_node.py", node.get("launch-prefix"))
        group = root.find("./group[@unless='$(arg height_filter)']")
        self.assertIn("point_to_scan.launch", group.find("include").get("file"))
        self.assertEqual(group.find("param").get("value"), "-0.80")
        self.assertFalse([i for i in root.findall("include") if "point_to_scan" in i.get("file")])


if __name__ == "__main__":
    unittest.main()
