"""Patrol layer: route parsing, bundle freeze/verify, Hiking status reading, mission state machine.

No ROS. The closed-loop checks drive the real Navigator through tools/nav_sim.SimBridge
(planner, lidar and Hiking are stand-ins there), so they test the mission logic, not the robot.
"""
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE / "tools")]

from mock_rosbridge import write_demo_map  # noqa: E402
from nav_sim import Grid, SimBridge  # noqa: E402
from patrol_core import (PatrolRunner, RouteError, WalkTracker, Waypoint,  # noqa: E402
                         latest_status_file, parse_route, read_hiking_phase, verify_manifest)
import route_lint  # noqa: E402

START = (0.0, -0.4, 0.0)


def route(waypoints, **extra):
    data = {"version": 1, "start": {"x": START[0], "y": START[1], "yaw_deg": 0.0},
            "waypoints": waypoints}
    data.update(extra)
    return parse_route(data)


class RouteTests(unittest.TestCase):
    def test_valid_route_ends_at_the_start_mark(self):
        r = route([{"name": "a", "x": 1, "y": 2, "yaw_deg": 90, "dwell_s": 3}, {"x": 2, "y": 2}])
        legs = r.legs()
        self.assertEqual([w.name for w in legs], ["a", "wp2", "start"])
        self.assertAlmostEqual(legs[0].yaw, math.pi / 2)
        self.assertIsNone(legs[1].yaw)
        self.assertEqual((legs[-1].x, legs[-1].y), START[:2])

    def test_rejects_bad_routes(self):
        bad = [
            {"version": 2, "start": {"x": 0, "y": 0, "yaw_deg": 0}, "waypoints": [{"x": 1, "y": 1}]},
            {"version": 1, "start": {"x": 0, "y": 0}, "waypoints": [{"x": 1, "y": 1}]},          # no start yaw
            {"version": 1, "start": {"x": 0, "y": 0, "yaw_deg": 0}, "waypoints": []},
            {"version": 1, "start": {"x": 0, "y": 0, "yaw_deg": 0}, "waypoints": [{"x": "1", "y": 1}]},
            {"version": 1, "start": {"x": 0, "y": 0, "yaw_deg": 0}, "waypoints": [{"x": 1, "y": 1, "z": 0}]},
            {"version": 1, "start": {"x": 0, "y": 0, "yaw_deg": 0},
             "waypoints": [{"name": "a", "x": 1, "y": 1}, {"name": "a", "x": 2, "y": 1}]},
            {"version": 1, "start": {"x": 0, "y": 0, "yaw_deg": 0}, "waypoints": [{"x": float("nan"), "y": 1}]},
            {"version": 1, "start": {"x": 0, "y": 0, "yaw_deg": 0}, "waypoints": [{"x": 1, "y": 1}],
             "on_blocked": {"alarm_s": 60, "pause_s": 30}},                                       # pause < alarm
        ]
        for data in bad:
            with self.assertRaises(RouteError, msg=str(data)):
                parse_route(data)


def write_bundle(directory, waypoints):
    write_demo_map(directory)          # writes demo_site.pgm; a bundle always names it map.pgm
    os.rename(os.path.join(directory, "demo_site.pgm"), os.path.join(directory, "map.pgm"))
    meta = Path(directory, "map.yaml").read_text().replace("image: demo_site.pgm", "image: map.pgm")
    Path(directory, "map.yaml").write_text(meta)
    Path(directory, "map.pcd").write_bytes(b"# fake pcd for tests\n")
    Path(directory, "map_body_seed.json").write_text(json.dumps(
        {"frame": "map", "child_frame": "body", "position": [START[0] + 0.1, START[1], 0.0],
         "quaternion": [0.0, 0.0, 0.0, 1.0]}))
    import yaml
    Path(directory, "route.yaml").write_text(yaml.safe_dump(
        {"version": 1, "start": {"x": START[0], "y": START[1], "yaw_deg": 0.0}, "waypoints": waypoints}))


class BundleTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()

    def tearDown(self):
        for root, _dirs, files in os.walk(self.dir):
            for f in files:
                os.chmod(os.path.join(root, f), 0o644)
        shutil.rmtree(self.dir)

    def test_lint_freeze_verify_and_tamper(self):
        write_bundle(self.dir, [{"name": "aisle", "x": 3.5, "y": 1.8, "yaw_deg": 90}])
        errors, _w, info = route_lint.lint(self.dir)
        self.assertEqual(errors, [], info)
        self.assertEqual(verify_manifest(self.dir)[0][:10], "not frozen")
        self.assertEqual(route_lint.main([self.dir, "--freeze"]), 0)
        self.assertEqual(verify_manifest(self.dir), [])
        self.assertEqual(route_lint.main([self.dir, "--freeze"]), 1)       # frozen once, never rewritten
        path = os.path.join(self.dir, "route.yaml")
        os.chmod(path, 0o644)
        with open(path, "a") as fh:
            fh.write("# edited after freeze\n")
        self.assertEqual(verify_manifest(self.dir), ["route.yaml changed since freeze"])

    def test_lint_catches_rack_goals_and_head_on_goals(self):
        write_bundle(self.dir, [{"name": "in_rack", "x": 3.0, "y": 0.9},
                                {"name": "head_on", "x": 6.29, "y": 0.78},
                                {"name": "near_unknown", "x": 8.0, "y": 1.8}])
        errors, _w, _i = route_lint.lint(self.dir)
        text = "\n".join(errors)
        self.assertIn("in_rack (#1) is on an occupied cell", text)
        self.assertIn("leg start -> in_rack: no path", text)
        self.assertIn("head_on:", text)       # the 0.6 m stop zone would hold it short (nav sim known limit)
        self.assertIn("near_unknown (#3) is 0.45 m from unknown space", text)

    def test_lint_seed_far_from_start_is_an_error(self):
        write_bundle(self.dir, [{"name": "far", "x": 8.0, "y": 1.8}])
        Path(self.dir, "map_body_seed.json").write_text(json.dumps(
            {"frame": "map", "child_frame": "body", "position": [2.0, 0.0, 0.0], "quaternion": [0, 0, 0, 1]}))
        errors, _w, _i = route_lint.lint(self.dir)
        self.assertTrue(any("from the start mark" in e for e in errors), errors)


class WalkTrackerTests(unittest.TestCase):
    """Second review 2026-11-30: may the bundle seed (the start mark) still be used?"""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.marker = os.path.join(self.dir, "run", "g1_patrol_walked_boot1")
        self.start = Waypoint("start", 5.0, 3.0, math.radians(100.0))     # far from the map origin

    def tearDown(self):
        shutil.rmtree(self.dir)

    def feed(self, w, t0, seconds, phase, pose, loc_ok=False, bridge_ok=True):
        t = t0
        while t < t0 + seconds:
            p = pose(t) if callable(pose) else pose
            w.update(t, phase, bridge_ok, {"pose": p, "loc_ok": loc_ok})
            t += 0.1
        return t

    def test_stepping_on_the_mark_in_hiking_is_not_walking(self):
        w = WalkTracker(self.start, self.marker)
        jitter = lambda t: [0.03 * math.sin(3 * t), 0.02 * math.cos(2 * t), math.radians(4) * math.sin(t)]  # noqa: E731
        t = self.feed(w, 0.0, 5.0, "MANUAL_HIKING_ZERO", jitter)
        t = self.feed(w, t, 20.0, "MANUAL_HIKING", jitter)       # the old rule: walked here
        self.assertFalse(w.walked)
        self.assertFalse(os.path.exists(self.marker))

    def test_odometry_before_the_relocalization_detects_a_walk_and_remembers_it(self):
        w = WalkTracker(self.start, self.marker)
        self.feed(w, 0.0, 4.0, "MANUAL_HIKING", lambda t: [0.15 * t, 0.0, 0.0])
        self.assertEqual((w.walked, w.why), (True, "odometry"))
        self.assertTrue(os.path.isfile(self.marker))
        again = WalkTracker(self.start, self.marker)              # node restarted in the same boot
        self.assertEqual((again.walked, again.why), (True, "marker"))

    def test_a_turn_on_the_spot_counts(self):
        w = WalkTracker(self.start, self.marker)
        self.feed(w, 0.0, 3.0, "MANUAL_HIKING", lambda t: [0.0, 0.0, 0.5 + 0.2 * t])
        self.assertEqual(w.why, "odometry")

    def test_the_relocalization_jump_is_not_walking_but_leaving_the_mark_is(self):
        w = WalkTracker(self.start, self.marker)
        t = self.feed(w, 0.0, 3.0, "MANUAL_HIKING_ZERO", [0.0, 0.0, 0.0])
        # loc_ok one frame before the TF moves to the seed, then on the seed
        t = self.feed(w, t, 0.1, "MANUAL_HIKING_ZERO", [0.0, 0.0, 0.0], loc_ok=True)
        t = self.feed(w, t, 5.0, "MANUAL_HIKING_ZERO", [5.05, 3.02, 1.74], loc_ok=True)
        self.assertFalse(w.walked)
        self.feed(w, t, 5.0, "MANUAL_HIKING", [6.0, 3.0, 1.74], loc_ok=True)
        self.assertEqual(w.why, "away_from_start")

    def test_blind_falls_back_to_the_walking_phases(self):
        w = WalkTracker(self.start, self.marker)
        self.feed(w, 0.0, 5.0, "MANUAL_HIKING_ZERO", None, bridge_ok=False)
        self.assertFalse(w.walked)
        self.feed(w, 5.0, 1.0, "MANUAL_HIKING", None, bridge_ok=False)
        self.assertEqual(w.why, "unmeasured:MANUAL_HIKING")

    def test_after_a_localization_loss_the_pose_is_no_odometry(self):
        w = WalkTracker(self.start, self.marker)
        t = self.feed(w, 0.0, 4.0, "MANUAL_HIKING_ZERO", [5.0, 3.0, 1.74], loc_ok=True)
        # WK restarted: odometry restarts at (0, 0) wherever the robot is; standing is fine,
        # but a walking phase while blind counts (cannot be measured any more)
        t = self.feed(w, t, 3.0, "MANUAL_HIKING_ZERO", [0.0, 0.0, 0.0])
        self.assertFalse(w.walked)
        self.feed(w, t, 1.0, "AUTO_NAV", [0.0, 0.0, 0.0])
        self.assertEqual(w.why, "unmeasured:AUTO_NAV")

    def test_a_patrol_goal_marks_it(self):
        w = WalkTracker(self.start, self.marker)
        self.assertTrue(w.mark("patrol_goal"))
        self.assertFalse(w.mark("patrol_goal"))
        self.assertTrue(WalkTracker(self.start, self.marker).walked)


class PatrolNodeSmokeTests(unittest.TestCase):
    """patrol_runner.Node with fake rospy: the walked marker and the seed relocalization."""

    def setUp(self):
        sys.path.insert(0, str(HERE / "tests"))
        try:
            from test_loc_suspect import _fake_ros
        finally:
            sys.path.remove(str(HERE / "tests"))
        import importlib
        import types
        self.dir = tempfile.mkdtemp()
        self.bundle = os.path.join(self.dir, "bundle")
        os.mkdir(self.bundle)
        write_bundle(self.bundle, [{"name": "far", "x": 8.0, "y": 1.8}])
        self.mods, self.subs, self.params = _fake_ros()
        tf = types.ModuleType("tf")
        tf.transformations = types.ModuleType("tf.transformations")
        tf.transformations.euler_from_quaternion = lambda q: (0.0, 0.0, 0.0)
        tf.transformations.quaternion_from_euler = lambda r, p, y: (0.0, 0.0, 0.0, 1.0)
        self.mods.update({"tf": tf, "tf.transformations": tf.transformations})
        self.params.update({"~bundle": self.bundle, "~require_frozen": False,
                            "~log_dir": os.path.join(self.dir, "logs"),
                            "~runs_dir": os.path.join(self.dir, "runs"),
                            "~walked_marker_dir": os.path.join(self.dir, "run")})
        self.saved = {k: sys.modules.get(k) for k in list(self.mods) + ["patrol_runner"]}
        sys.modules.update(self.mods)
        sys.modules.pop("patrol_runner", None)
        self.pr = importlib.import_module("patrol_runner")
        self.said = []

    def tearDown(self):
        for k, v in self.saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v
        shutil.rmtree(self.dir)

    def node(self):
        n = self.pr.Node()
        n.voice.say = self.said.append
        n._reloc = lambda attempt: None          # no WK here: count the attempts only
        return n

    def test_early_walk_before_wk_disables_the_seed_and_says_so_once(self):
        n = self.node()
        state = {"pose": [0.6, 0.0, 0.0], "loc_ok": False, "why": "not_localized"}
        n.bridge, n.bridge_at = state, 10.0
        for k in range(5):
            n.tick(10.0 + 0.1 * k, 0.0)
        self.assertEqual(n.walk.why, "odometry")
        self.assertEqual(n.reloc_tries, 0)
        self.assertEqual(self.said.count("定位失败，机器人已离开起点，请放回起点后重启机器人"), 1)
        n.log_file.close()
        restarted = self.node()                  # same boot: the marker remembers
        self.assertTrue(restarted.walk.walked)
        restarted.log_file.close()

    def test_on_the_mark_the_seed_is_tried(self):
        n = self.node()
        n.bridge, n.bridge_at = {"pose": [0.02, 0.01, 0.0], "loc_ok": False, "why": "not_localized"}, 10.0
        n.tick(10.0, 0.0)
        self.assertFalse(n.walk.walked)
        self.assertEqual(n.reloc_tries, 1)
        n.log_file.close()


class StatusTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.dir)

    def _status(self, name, **fields):
        d = Path(self.dir, name, "session")
        d.mkdir(parents=True)
        (d / "status.json").write_text(json.dumps(fields))
        return str(d / "status.json")

    def test_latest_round_and_freshness(self):
        self._status("direct_live_r000009_x", t=100.0, phase="AUTO_NAV")
        newest = self._status("direct_live_r000011_y", t=200.0, phase="MANUAL_HIKING")
        Path(self.dir, "direct_live_r000012_z").mkdir()          # round started, no status yet
        Path(self.dir, "other_run").mkdir()
        self.assertEqual(latest_status_file(self.dir), newest)
        self.assertEqual(read_hiking_phase(newest, 201.0), ("MANUAL_HIKING", "ok"))
        self.assertEqual(read_hiking_phase(newest, 203.0), (None, "status_stale"))
        self.assertEqual(read_hiking_phase(None, 0.0), (None, "no_session"))

    def test_finished_or_broken_session_is_no_phase(self):
        done = self._status("direct_live_r000001_a", t=10.0, phase="AUTO_NAV", session_finished=True)
        self.assertEqual(read_hiking_phase(done, 10.5)[0], None)
        stopping = self._status("direct_live_r000002_a", t=10.0, phase="AUTO_NAV", stop_at=9.0)
        self.assertEqual(read_hiking_phase(stopping, 10.5), (None, "session_stopping"))
        broken = Path(self.dir, "broken.json")
        broken.write_text("{")
        self.assertEqual(read_hiking_phase(str(broken), 0.0), (None, "status_unreadable"))


def says(actions):
    return [a[1] for a in actions if a[0] == "say"]


class RunnerUnitTests(unittest.TestCase):
    def setUp(self):
        self.r = PatrolRunner(route([{"name": "a", "x": 1.0, "y": 0.0}]))

    def bridge(self, **kw):
        b = {"loc_ok": True, "why": "no_goal", "goal": None, "nav": {"goal_id": 0}}
        b.update(kw)
        return b

    def test_starts_only_on_an_auto_nav_entry_it_saw(self):
        out = self.r.step(0.0, "AUTO_NAV", self.bridge(), 0.0)    # already in AUTO_NAV at node start
        self.assertEqual(self.r.state, "READY")
        out = self.r.step(0.1, "AUTO_NAV", self.bridge(), 0.0)
        self.assertNotIn("goal", [a[0] for a in out])
        self.r.step(0.2, "MANUAL_HIKING", self.bridge(), 0.0)
        out = self.r.step(0.3, "AUTO_NAV", self.bridge(), 0.0)
        self.assertIn(("goal", (1.0, 0.0, None)), out)
        self.assertEqual(self.r.state, "GOTO")

    def test_no_start_without_localization(self):
        self.r.step(0.0, "MANUAL_HIKING", self.bridge(loc_ok=False), 0.0)
        out = self.r.step(0.1, "AUTO_NAV", self.bridge(loc_ok=False), 0.0)
        self.assertEqual(self.r.state, "WAIT_LOC")
        self.assertIn("定位未就绪，不能开始巡检", says(out))
        self.assertNotIn("goal", [a[0] for a in out])

    def test_stale_bridge_is_said_once_and_goal_waits(self):
        self.r.step(0.0, "MANUAL_HIKING", self.bridge(), 0.0)
        self.r.step(0.1, "AUTO_NAV", self.bridge(), 0.0)
        out1 = self.r.step(0.2, "AUTO_NAV", self.bridge(), 5.0)
        out2 = self.r.step(0.3, "AUTO_NAV", self.bridge(), 6.0)
        self.assertEqual(says(out1), ["导航程序没有响应"])
        self.assertEqual(says(out2), [])
        self.assertEqual(self.r.state, "GOTO")

    def test_goal_replaced_by_someone_else_pauses(self):
        self.r.step(0.0, "MANUAL_HIKING", self.bridge(), 0.0)
        self.r.step(0.1, "AUTO_NAV", self.bridge(), 0.0)
        self.r.step(0.2, "AUTO_NAV", self.bridge(goal=[1.0, 0.0, None], nav={"goal_id": 5}), 0.0)
        out = self.r.step(0.3, "AUTO_NAV", self.bridge(goal=[3.0, 3.0, None], nav={"goal_id": 6}), 0.0)
        self.assertEqual(self.r.state, "PAUSED")
        self.assertIn("目标被外部修改，巡检暂停", says(out))

    def test_loc_suspect_is_said_once_and_needs_a_takeover(self):
        self.r.step(0.0, "MANUAL_HIKING", self.bridge(), 0.0)
        self.r.step(0.1, "AUTO_NAV", self.bridge(), 0.0)
        bound = dict(goal=[1.0, 0.0, None], nav={"goal_id": 5})
        self.r.step(0.2, "AUTO_NAV", self.bridge(**bound), 0.0)
        out1 = self.r.step(0.3, "AUTO_NAV", self.bridge(why="loc_suspect", health=False, **bound), 0.0)
        out2 = self.r.step(0.4, "AUTO_NAV", self.bridge(why="loc_suspect", health=False, **bound), 0.0)
        self.assertEqual(says(out1), ["定位可疑，原地等待，请接管后按L1继续"])
        self.assertEqual(out2, [])                                  # no goal re-sent: the latch stays
        self.assertIn(("cancel",), self.r.step(0.5, "MANUAL_HIKING", self.bridge(why="loc_suspect", **bound), 0.0))
        # What the bridge really reports after that cancel (review 2026-11-30): still latched,
        # but a healthy zero, so the author lets the operator's L1 into AUTO_NAV.
        idle = self.bridge(why="loc_suspect_idle", health=True, loc_suspect=True, goal=None, nav={"goal_id": 6})
        out = self.r.step(0.6, "AUTO_NAV", idle, 0.0)
        self.assertIn(("goal", (1.0, 0.0, None)), out)              # the resume goal unlatches it

    # -- review 2026-11-30: unknown phase reads, loc_suspect during a dwell
    def goals(self, out):
        return [a for a in out if a[0] in ("goal", "cancel")]

    def test_restart_in_auto_nav_then_a_stale_read_is_not_an_entry(self):
        self.r.step(0.0, "AUTO_NAV", self.bridge(), 0.0)          # node restarted inside AUTO_NAV
        self.assertEqual(self.r.step(0.1, None, self.bridge(), 0.0), [])
        out = self.r.step(0.2, "AUTO_NAV", self.bridge(), 0.0)
        self.assertEqual((self.goals(out), self.r.state), ([], "READY"))
        self.r.step(0.3, "MANUAL_HIKING", self.bridge(), 0.0)      # a real L1 still starts it
        self.assertIn(("goal", (1.0, 0.0, None)), self.r.step(0.4, "AUTO_NAV", self.bridge(), 0.0))

    def test_short_unknown_phase_in_goto_keeps_the_goal(self):
        bound = dict(goal=[1.0, 0.0, None], nav={"goal_id": 5})
        self.r.step(0.0, "MANUAL_HIKING", self.bridge(), 0.0)
        self.r.step(0.1, "AUTO_NAV", self.bridge(), 0.0)
        self.r.step(0.2, "AUTO_NAV", self.bridge(**bound), 0.0)
        for k in range(30):                                        # 3 s unreadable < 5 s
            self.assertEqual(self.goals(self.r.step(0.3 + 0.1 * k, None, self.bridge(**bound), 0.0)), [])
        out = self.r.step(3.4, "AUTO_NAV", self.bridge(**bound), 0.0)
        self.assertEqual((self.goals(out), self.r.state, self.r.bound_id), ([], "GOTO", 5))

    def test_long_unknown_phase_pauses_and_needs_a_real_reentry(self):
        bound = dict(goal=[1.0, 0.0, None], nav={"goal_id": 5})
        self.r.step(0.0, "MANUAL_HIKING", self.bridge(), 0.0)
        self.r.step(0.1, "AUTO_NAV", self.bridge(), 0.0)
        self.r.step(0.2, "AUTO_NAV", self.bridge(**bound), 0.0)
        out = []
        for k in range(60):
            out += self.r.step(0.3 + 0.1 * k, None, self.bridge(**bound), 0.0)
        self.assertEqual((self.goals(out), self.r.state), ([("cancel",)], "PAUSED"))
        self.assertIn("读不到运控状态，巡检暂停", says(out))
        self.assertEqual(self.goals(self.r.step(7.0, "AUTO_NAV", self.bridge(**bound), 0.0)), [])
        self.r.step(7.1, "MANUAL_HIKING", self.bridge(**bound), 0.0)
        self.assertIn(("goal", (1.0, 0.0, None)), self.r.step(7.2, "AUTO_NAV", self.bridge(**bound), 0.0))

    def test_loc_suspect_during_a_dwell_holds_the_next_leg(self):
        r = PatrolRunner(route([{"name": "a", "x": 1.0, "y": 0.0, "dwell_s": 5},
                                {"name": "b", "x": 2.0, "y": 0.0}]))
        bound = dict(goal=[1.0, 0.0, None], nav={"goal_id": 5})
        r.step(0.0, "MANUAL_HIKING", self.bridge(), 0.0)
        r.step(0.1, "AUTO_NAV", self.bridge(), 0.0)
        r.step(0.2, "AUTO_NAV", self.bridge(**bound), 0.0)
        r.step(0.3, "AUTO_NAV", self.bridge(why="arrived", **bound), 0.0)
        self.assertEqual(r.state, "DWELL")
        # the pose slid while standing; pose_stale may mask why, the flag still counts
        out = []
        for k, why in enumerate(["loc_suspect"] * 30 + ["pose_stale"] * 50):
            out += r.step(1.0 + 0.1 * k, "AUTO_NAV", self.bridge(why=why, loc_suspect=True, **bound), 0.0)
        self.assertEqual((self.goals(out), r.state), ([], "DWELL"))
        self.assertEqual(says(out), ["定位可疑，原地等待，请接管后按L1继续"])
        self.assertIn(("cancel",), r.step(9.0, "MANUAL_HIKING", self.bridge(loc_suspect=True, **bound), 0.0))
        idle = self.bridge(why="loc_suspect_idle", health=True, loc_suspect=True, goal=None, nav={"goal_id": 6})
        self.assertIn(("goal", (1.0, 0.0, None)), r.step(9.1, "AUTO_NAV", idle, 0.0))   # takeover + L1

    def test_dwell_without_suspect_still_advances(self):
        r = PatrolRunner(route([{"name": "a", "x": 1.0, "y": 0.0, "dwell_s": 2},
                                {"name": "b", "x": 2.0, "y": 0.0}]))
        bound = dict(goal=[1.0, 0.0, None], nav={"goal_id": 5})
        r.step(0.0, "MANUAL_HIKING", self.bridge(), 0.0)
        r.step(0.1, "AUTO_NAV", self.bridge(), 0.0)
        r.step(0.2, "AUTO_NAV", self.bridge(**bound), 0.0)
        r.step(0.3, "AUTO_NAV", self.bridge(why="arrived", **bound), 0.0)
        self.assertEqual(self.goals(r.step(1.0, "AUTO_NAV", self.bridge(why="arrived", **bound), 0.0)), [])
        self.assertIn(("goal", (2.0, 0.0, None)), r.step(2.4, "AUTO_NAV", self.bridge(why="arrived", **bound), 0.0))

    # -- second review 2026-11-30: watchdogs, bridge restart, no false suspect voice
    def _bound(self, **kw):
        self.r.step(0.0, "MANUAL_HIKING", self.bridge(), 0.0)
        self.r.step(0.1, "AUTO_NAV", self.bridge(), 0.0)
        b = dict(goal=[1.0, 0.0, None], nav={"goal_id": 5}, session="s1", health=True, why="straight",
                 pose=[0.0, 0.0, 0.0])
        b.update(kw)
        self.r.step(0.2, "AUTO_NAV", self.bridge(**b), 0.0)
        self.assertEqual(self.r.bound_id, 5)
        return b

    def run_for(self, t0, seconds, state, dt=0.1):
        out = []
        for k in range(int(seconds / dt)):
            out += self.r.step(t0 + k * dt, "AUTO_NAV", self.bridge(**state(t0 + k * dt)), 0.0)
        return out

    def test_an_unhealthy_bridge_is_announced_then_labelled(self):
        b = self._bound()
        bad = dict(b, health=False, why="path_stale")
        out = self.run_for(1.0, 200.0, lambda t: bad)
        spoken = says(out)
        self.assertEqual(spoken[0], "导航异常，原地等待")
        self.assertIn("导航异常，需要人工处理", spoken)
        self.assertEqual(spoken.count("导航异常，原地等待"), 3)        # 30 s, 60 s, 90 s; then the pause text
        self.assertEqual(self.r.status()["state"], "PAUSED_FAULT")
        self.assertEqual(self.goals(out), [])                         # it never cancels or re-sends
        out = self.r.step(300.0, "AUTO_NAV", self.bridge(**b), 0.0)
        self.assertIn("导航恢复", says(out))
        self.assertEqual(self.r.status()["state"], "GOTO")

    def test_a_short_fault_is_not_announced(self):
        b = self._bound()
        out = self.run_for(1.0, 5.0, lambda t: dict(b, health=False, why="pose_jump"))
        out += self.run_for(6.0, 5.0, lambda t: b)
        self.assertEqual(says(out), [])

    def test_healthy_without_a_plan_counts_as_a_fault(self):
        b = self._bound()
        out = self.run_for(1.0, 40.0, lambda t: dict(b, why="waiting_plan"))
        self.assertEqual(says(out), ["导航异常，原地等待"])

    def test_no_progress_is_announced_when_nothing_else_talks(self):
        # re-align turns keep resetting the bridge's blocked timer: blocked_s never reaches alarm_s
        b = self._bound()

        def dither(t):
            phase = int(t) % 10
            return dict(b, why="turn" if phase == 0 else "blocked_forward",
                        nav={"goal_id": 5, "blocked_s": None if phase == 0 else float(phase)})
        out = self.run_for(1.0, 130.0, dither)
        self.assertEqual(says(out), ["长时间没有进展，需要人工检查"])
        self.assertEqual(self.r.status()["state"], "PAUSED_FAULT")
        out = self.r.step(140.0, "AUTO_NAV", self.bridge(**dict(b, pose=[0.5, 0.0, 0.0])), 0.0)
        self.assertEqual(self.r.status()["state"], "GOTO")
        self.assertIn("progress_resumed", [a[1]["event"] for a in out if a[0] == "event"])

    def test_no_progress_stays_quiet_while_the_blocked_alarm_talks(self):
        b = self._bound()
        out = self.run_for(1.0, 130.0, lambda t: dict(b, why="blocked_forward",
                                                     nav={"goal_id": 5, "blocked_s": t}))
        self.assertNotIn("长时间没有进展，需要人工检查", says(out))
        self.assertIn("前方有障碍，等待通行", says(out))

    def test_a_restarted_bridge_gets_the_goal_again(self):
        b = self._bound()
        fresh = dict(b, session="s2", goal=None, nav={"goal_id": 0}, why="no_goal")
        out = self.r.step(1.0, None, self.bridge(**fresh), 0.0)         # also on an unreadable phase tick
        out += self.r.step(1.1, "AUTO_NAV", self.bridge(**fresh), 0.0)
        self.assertIn(("goal", (1.0, 0.0, None)), out)
        self.assertIn("导航程序已重启，重新下发目标", says(out))
        self.assertNotIn("目标被外部修改，巡检暂停", says(out))
        self.r.step(1.2, "AUTO_NAV", self.bridge(**dict(fresh, goal=[1.0, 0.0, None], nav={"goal_id": 1})), 0.0)
        self.assertEqual((self.r.state, self.r.bound_id), ("GOTO", 1))

    def test_a_replaced_goal_from_the_same_bridge_still_pauses(self):
        b = self._bound()
        out = self.r.step(1.0, "AUTO_NAV", self.bridge(**dict(b, goal=[3.0, 3.0, None], nav={"goal_id": 6})), 0.0)
        self.assertEqual(self.r.state, "PAUSED")
        self.assertIn("目标被外部修改，巡检暂停", says(out))

    def test_resume_goal_with_a_stale_latched_state_is_not_announced(self):
        # Before the bridge has taken the resume goal, its state still shows the latch that this
        # goal clears: that must not produce a "suspect" announcement.
        self.r.step(0.0, "MANUAL_HIKING", self.bridge(), 0.0)
        old = self.bridge(why="loc_suspect_idle", health=True, loc_suspect=True, goal=None, nav={"goal_id": 3})
        out = self.r.step(0.1, "AUTO_NAV", old, 0.0)
        out += self.r.step(0.2, "AUTO_NAV", old, 0.0)
        out += self.r.step(0.3, "AUTO_NAV", self.bridge(goal=[1.0, 0.0, None], nav={"goal_id": 4}), 0.0)
        self.assertNotIn("定位可疑，原地等待，请接管后按L1继续", says(out))
        self.assertEqual(self.r.bound_id, 4)

    def test_unacknowledged_goal_is_resent_then_skipped(self):
        self.r.step(0.0, "MANUAL_HIKING", self.bridge(), 0.0)
        self.r.step(0.1, "AUTO_NAV", self.bridge(), 0.0)
        goals = 0
        for k in range(1, 200):
            out = self.r.step(0.1 + k * 0.1, "AUTO_NAV", self.bridge(), 0.0)
            goals += sum(1 for a in out if a[0] == "goal")
            if self.r.legs[self.r.i].name == "start":
                break
        self.assertEqual(goals, 3 + 1)     # 3 resends of "a", then the leg home
        self.assertEqual(self.r.skipped, ["a"])


class Hiking(SimBridge):
    """SimBridge whose velocities count only in AUTO_NAV (as the author does)."""

    accepts = False

    def tick(self):
        before = (self.x, self.y, self.yaw)
        super().tick()
        if not self.accepts:
            self.x, self.y, self.yaw = before
            self.v = self.w = 0.0


def run_patrol(grid, waypoints, phase_at, person_s=0.0, limit_s=400.0, on_step=None, refusals=None,
               **route_extra):
    """phase_at(t) -> the phase the operator asks for. Returns runner, sim, all actions, sayings.

    The author's gate is modelled: an L1 into AUTO_NAV only works on a healthy bridge stream
    (manual_sequence: auto_nav_requires_fresh_nav); until then the phase stays MANUAL_HIKING and
    the operator keeps pressing. Refused presses are appended to `refusals` (a list) if given.
    """
    clk = [0.0]
    sim = Hiking(grid, start=START, person_s=person_s, clock=lambda: clk[0])
    runner = PatrolRunner(route(waypoints, **route_extra))
    actions, last_plan = [], -1.0
    phase = None
    for k in range(int(limit_s * 20)):
        t = clk[0] = k / 20.0
        want = phase_at(t)
        if want == "AUTO_NAV" and phase != "AUTO_NAV":
            rec = getattr(sim, "record", None)
            if rec is not None and not rec["health"]:
                if refusals is not None:
                    refusals.append((t, rec["why"]))
                want = "MANUAL_HIKING"
        phase = want
        sim.accepts = phase == "AUTO_NAV"
        if t - last_plan >= 1.0:
            sim.planner_cycle()
            last_plan = t
        sim.tick()
        if k % 2 == 0:
            out = runner.step(t, phase, sim.state(), 0.05)
            actions.extend((t, a) for a in out)
            for a in out:
                if a[0] == "goal":
                    sim.set_goal(*a[1])
                elif a[0] == "cancel":
                    sim.cancel()
        if on_step is not None:
            on_step(t, runner, sim)
        if runner.state == "DONE":
            break
    return runner, sim, actions, [a[1] for _t, a in actions if a[0] == "say"]


def auto_from(t0):
    return lambda t: "AUTO_NAV" if t >= t0 else "MANUAL_HIKING"


class PatrolSimTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.mkdtemp()
        write_demo_map(cls.dir)
        cls.grid = Grid(str(Path(cls.dir) / "map.yaml"))

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.dir)

    def assertHome(self, sim):
        self.assertLess(math.hypot(sim.x - START[0], sim.y - START[1]), 0.3)

    def test_full_route_and_back_to_the_start_mark(self):
        wps = [{"name": "far", "x": 8.0, "y": 1.8, "yaw_deg": 90, "dwell_s": 2},
               {"name": "aisle", "x": 3.5, "y": 1.8, "dwell_s": 2}]
        runner, sim, actions, spoken = run_patrol(self.grid, wps, auto_from(1.0))
        self.assertEqual(runner.state, "DONE", spoken)
        arrived = [a[1]["name"] for _t, a in actions if a[0] == "event" and a[1].get("event") == "arrived"]
        self.assertEqual(arrived, ["far", "aisle", "start"])
        self.assertEqual(runner.skipped, [])
        self.assertHome(sim)
        self.assertEqual(spoken[0], "定位就绪，按L1开始巡检")
        self.assertIn("巡检完成，已回到起点", spoken)

    def test_operator_takeover_pauses_and_l1_resumes(self):
        def phase(t):
            return "MANUAL_HIKING" if t < 1.0 or 12.0 <= t < 20.0 else "AUTO_NAV"
        wps = [{"name": "far", "x": 8.0, "y": 1.8}]
        runner, sim, actions, spoken = run_patrol(self.grid, wps, phase)
        self.assertEqual(runner.state, "DONE", spoken)
        kinds = [(round(t), a[0]) for t, a in actions if a[0] in ("goal", "cancel")]
        self.assertIn((12, "cancel"), kinds)
        self.assertIn("巡检暂停", spoken)
        self.assertIn("继续巡检，前往第1点", spoken)
        self.assertHome(sim)

    def test_blocked_aisle_alarms_then_continues(self):
        # 20 s person in the 1.2 m aisle: no detour fits, the bridge holds zero; alarm at 5 s, pause label at 10 s
        wps = [{"name": "aisle", "x": 3.5, "y": 1.8}]
        runner, sim, actions, spoken = run_patrol(self.grid, wps, auto_from(1.0), person_s=20.0,
                                                  on_blocked={"alarm_s": 5, "alarm_every_s": 5,
                                                              "pause_s": 10, "pause_every_s": 5})
        self.assertEqual(runner.state, "DONE", spoken)
        self.assertIn("前方有障碍，等待通行", spoken)
        self.assertIn("通道被堵住，需要人工处理", spoken)
        self.assertIn("继续前进", spoken)
        events = [a[1]["event"] for _t, a in actions if a[0] == "event"]
        self.assertIn("paused_blocked", events)
        self.assertIn("unblocked", events)

    def test_loc_suspect_in_a_dwell_takeover_and_l1_resume_closed_loop(self):
        # The pose slides while the robot dwells; the patrol holds and asks for a takeover. The
        # operator takes over and presses L1: the author must accept it (healthy idle zero after
        # the patrol's cancel), the resume goal unlatches, and the route finishes. Before the
        # second review the bridge stayed health=false with no goal, so every L1 was refused.
        st = {"dwell": None, "takeover": None}

        def phase(t):
            if t < 1.0:
                return "MANUAL_HIKING"
            if st["takeover"] is not None and t < st["takeover"] + 3.0:
                return "MANUAL_HIKING"
            return "AUTO_NAV"

        def on_step(t, runner, sim):
            if st["dwell"] is None and runner.state == "DWELL":
                st["dwell"] = t
            if st["dwell"] is not None and st["takeover"] is None:
                slide = t - st["dwell"] - 4.0
                if slide > 0:
                    sim.loc_offset = (min(0.6, 0.2 * slide), 0.0, 0.0)
                if sim.record["loc_suspect"] and t > st["dwell"] + 10.0:
                    st["takeover"] = t
                    sim.loc_offset = (0.0, 0.0, 0.0)     # the operator walks it back / relocalizes
        refused = []
        wps = [{"name": "far", "x": 8.0, "y": 1.8, "dwell_s": 60}]
        runner, sim, actions, spoken = run_patrol(self.grid, wps, phase, on_step=on_step, refusals=refused,
                                                  limit_s=300.0)
        self.assertIsNotNone(st["takeover"])
        self.assertIn("定位可疑，原地等待，请接管后按L1继续", spoken)
        self.assertEqual(refused, [])
        self.assertIn("继续巡检，前往第1点", spoken)
        self.assertEqual(runner.state, "DONE", spoken)
        self.assertFalse(sim.record["loc_suspect"])
        self.assertHome(sim)

    def test_unreachable_waypoint_is_skipped_and_reported(self):
        wps = [{"name": "rack", "x": 3.0, "y": 0.9}, {"name": "far", "x": 8.0, "y": 1.8}]
        runner, sim, _a, spoken = run_patrol(self.grid, wps, auto_from(1.0))
        self.assertEqual(runner.state, "DONE", spoken)
        self.assertEqual(runner.skipped, ["rack"])
        self.assertIn("第1点无法到达，跳过", spoken)
        self.assertIn("巡检结束，有1个点没有到达", spoken)
        self.assertHome(sim)


if __name__ == "__main__":
    unittest.main()
