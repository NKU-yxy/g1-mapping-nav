"""loc_suspect: the map pose moved while every command was zero (2026-11-30).

Background: 11-27 corridor run, after R2 the map pose slid back ~2 m along the
corridor while the robot stood still. WK corrects map->odom at 1 Hz, so such a
slide can arrive as steps below the pose_jump threshold (0.25 m per tick).
"""
import importlib
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import types
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE / "tools")]

from hiking_nav_core import HealthMonitor  # noqa: E402
from nav_sim import Box, Grid, SimBridge, VirtualClock, run_virtual  # noqa: E402

# The motion controller is a separate, closed component. Set G1_AUTHOR_RUNTIME to its runtime
# directory to run the cross-repo contract test (skipped otherwise).
AUTHOR_RUNTIME = Path(os.environ.get("G1_AUTHOR_RUNTIME") or "/nonexistent")
OK = dict(pose_age=0.05, scan_age=0.1, path_age=1.0, reloc_ok=True, reloc_age=0.5)
DT = 0.05


def feed(h, t0, seconds, pose_at, cmd=(0.0, 0.0), adopted=True):
    """20 Hz ticks like the bridge: pose sample, health check, command sent. Returns (t, last why)."""
    t, why = t0, None
    for k in range(int(round(seconds / DT))):
        t = t0 + k * DT
        h.pose_sample(t, pose_at(t))
        why = h.check(t, **OK)
        h.command_sample(t, cmd[0], cmd[1], adopted)
    return t + DT, why


class HealthLocSuspectTests(unittest.TestCase):
    def test_slow_slide_while_holding_zero_latches(self):
        h = HealthMonitor()
        t, why = feed(h, 0.0, 3.0, lambda t: (1.0, 2.0, 0.3))
        self.assertIsNone(why)
        # 11-27-like slide: 0.2 m every second along the corridor, never a pose_jump
        t, why = feed(h, t, 1.0, lambda _t: (1.2, 2.0, 0.3))
        self.assertIsNone(why)
        t, why = feed(h, t, 1.0, lambda _t: (1.4, 2.0, 0.3))
        self.assertEqual(why, "loc_suspect")
        self.assertEqual(h.jumps, 0)
        self.assertAlmostEqual(h.loc_suspect["moved_m"], 0.4, places=2)
        # latched: still suspect after the pose comes back, and while commands stay zero
        t, why = feed(h, t, 2.0, lambda _t: (1.0, 2.0, 0.3))
        self.assertEqual(why, "loc_suspect")
        h.reset_loc_suspect(t)
        t, why = feed(h, t, 1.0, lambda _t: (1.0, 2.0, 0.3))
        self.assertIsNone(why)
        self.assertEqual(h.loc_suspects, 1)

    def test_turn_in_place_of_the_map_pose_latches(self):
        h = HealthMonitor()
        t, _ = feed(h, 0.0, 3.0, lambda t: (0.0, 0.0, 0.0))
        t, why = feed(h, t, 2.0, lambda t: (0.0, 0.0, math.radians(11.0) * min(1.0, (t - 3.0) / 1.5)))
        self.assertEqual(why, "loc_suspect")
        self.assertGreater(h.loc_suspect["turned_deg"], 10.0)

    def test_moving_commands_never_latch(self):
        h = HealthMonitor()
        t, why = feed(h, 0.0, 10.0, lambda t: (0.5 * t, 0.0, 0.0), cmd=(0.5, 0.0))
        self.assertIsNone(why)
        t, why = feed(h, t, 10.0, lambda t: (5.0, 0.0, 0.6 * (t - 10.0)), cmd=(0.0, 0.6))
        self.assertIsNone(why)
        self.assertIsNone(h.loc_suspect)

    def test_coast_after_a_stop_is_not_suspect(self):
        # Hiking keeps going ~0.2 m and turns ~7.9 deg after a zero command (lags 0.4 s / 0.23 s)
        h = HealthMonitor()
        t, _ = feed(h, 0.0, 4.0, lambda t: (0.5 * t, 0.0, 0.0), cmd=(0.5, 0.0))
        x0 = 0.5 * (t - DT)
        t, why = feed(h, t, 10.0, lambda s: (x0 + 0.2 * (1.0 - math.exp(-(s - 4.0) / 0.4)), 0.0, 0.0))
        self.assertIsNone(why)
        t, _ = feed(h, t, 3.0, lambda s: (x0 + 0.2, 0.0, 0.6 * (s - 14.0)), cmd=(0.0, 0.6))
        a0 = 0.6 * (t - DT - 14.0)
        t, why = feed(h, t, 10.0, lambda s: (x0 + 0.2, 0.0, a0 + math.radians(7.9) * (1 - math.exp(-(s - 17.0) / 0.23))))
        self.assertIsNone(why)
        self.assertLess(h.still_moved[0], 0.05)

    def test_not_adopted_counts_as_zero(self):
        # health false / nothing sent / shadow: Hiking is not moving on our commands
        h = HealthMonitor()
        t, why = feed(h, 0.0, 6.0, lambda t: (0.5 * t, 0.0, 0.0), cmd=(0.5, 0.0), adopted=False)
        self.assertEqual(why, "loc_suspect")

    def test_commands_below_the_author_envelope_count_as_zero(self):
        h = HealthMonitor()
        t, why = feed(h, 0.0, 6.0, lambda t: (0.1 * t, 0.0, 0.0), cmd=(0.2, 0.04))
        self.assertEqual(why, "loc_suspect")

    def test_disabled_and_priority(self):
        h = HealthMonitor(loc_suspect_m=0.0)
        _t, why = feed(h, 0.0, 6.0, lambda t: (0.5 * t, 0.0, 0.0))
        self.assertIsNone(why)
        h = HealthMonitor()
        t, _ = feed(h, 0.0, 3.0, lambda t: (0.0, 0.0, 0.0))
        h.pose_sample(t, (2.0, 0.0, 0.0))                 # one 2 m jump: pose_jump AND loc_suspect
        self.assertEqual(h.jumps, 1)
        self.assertEqual(h.check(t, **OK), "loc_suspect")
        self.assertEqual(h.check(t, **dict(OK, pose_age=None)), "pose_stale")
        self.assertEqual(h.check(t + 5.0, **dict(OK, reloc_ok=False)), "loc_suspect")

    # -- second review 2026-11-30
    def test_the_boot_relocalization_jump_does_not_latch(self):
        # Before the seed relocalization WK publishes map->local = identity (health false:
        # not_localized, so every command counts as quiet); the relocalization then moves the
        # map pose to the start mark. Any seed away from the map origin.
        seed = (-0.1, -0.3, math.radians(100.0))
        for settle_frames in (0, 1, 2):        # the TF may follow the ICP status by a frame or two
            with self.subTest(settle_frames=settle_frames):
                h, t = HealthMonitor(), 0.0
                for _ in range(80):
                    h.pose_sample(t, (0.0, 0.0, 0.0), localized=False)
                    h.command_sample(t, 0.0, 0.0, adopted=False)
                    t += DT
                for k in range(80):
                    h.pose_sample(t, (0.0, 0.0, 0.0) if k < settle_frames else seed, localized=True)
                    h.command_sample(t, 0.0, 0.0, adopted=False)
                    t += DT
                self.assertIsNone(h.loc_suspect)
                self.assertIsNone(h.check(t, **OK))

    def test_a_slide_after_the_relocalization_still_latches(self):
        h, t = HealthMonitor(), 0.0
        for _ in range(40):
            h.pose_sample(t, (0.0, 0.0, 0.0), localized=False)
            h.command_sample(t, 0.0, 0.0, adopted=False)
            t += DT
        t, why = feed(h, t, 3.0, lambda _t: (1.0, 2.0, 0.3))
        self.assertIsNone(why)
        t, why = feed(h, t, 2.0, lambda s: (1.0 + 0.2 * (s - t), 2.0, 0.3))
        self.assertEqual(why, "loc_suspect")

    def test_losing_the_localization_drops_the_anchor(self):
        h = HealthMonitor()
        t, _ = feed(h, 0.0, 3.0, lambda _t: (1.0, 2.0, 0.3))
        self.assertIsNotNone(h.quiet_anchor)
        h.pose_sample(t, (5.0, 2.0, 0.3), localized=False)   # a new relocalization is coming
        self.assertIsNone(h.quiet_anchor)
        self.assertIsNone(h.loc_suspect)

    def test_the_latch_refuses_driving_only(self):
        h = HealthMonitor()
        t, _ = feed(h, 0.0, 3.0, lambda _t: (1.0, 2.0, 0.3))
        t, why = feed(h, t, 1.0, lambda _t: (1.5, 2.0, 0.3))
        self.assertEqual(why, "loc_suspect")
        self.assertIsNone(h.check(t, goal_active=False, **OK))          # healthy zero, L1 can enter
        self.assertEqual(h.check(t, goal_active=True, **OK), "loc_suspect")
        self.assertEqual(h.check(t, goal_active=False, **dict(OK, pose_age=None)), "pose_stale")
        self.assertEqual(h.check(t, goal_active=False, **dict(OK, reloc_ok=False)), "not_localized")
        self.assertIsNotNone(h.loc_suspect)                              # still latched

    def test_a_jump_while_moving_is_only_a_pose_jump(self):
        h = HealthMonitor()
        t, _ = feed(h, 0.0, 3.0, lambda t: (0.5 * t, 0.0, 0.0), cmd=(0.5, 0.0))
        h.pose_sample(t, (0.5 * t + 1.0, 0.0, 0.0))
        self.assertEqual(h.check(t, **OK), "pose_jump")
        self.assertIsNone(h.loc_suspect)


class SimLocSuspectTests(unittest.TestCase):
    """The robot holds zero in front of a box; then the localization slides along the corridor."""

    def test_slide_during_a_blocked_hold_latches_and_holds(self):
        t = 0.1
        grid = Grid.from_rects((14.0, 1.4), [(0, 0, 14, t), (0, 1.4 - t, 14, 1.4), (0, 0, t, 1.4),
                                             (14 - t, 0, 14, 1.4)], res=0.1)
        box = Box(6.5, 0.1, 6.9, 1.3)
        for seed in range(5):
            with self.subTest(seed=seed):
                clock = VirtualClock()
                sim = SimBridge(grid, start=(1.2, 0.7, 0.0), person_s=0.0, clock=clock, seed=seed,
                                world=lambda s, now: [box], costmap=True)
                self.assertIsNone(sim.set_goal(12.5, 0.7, None))
                st = {"block": None}

                def on_tick(s, rec):
                    if st["block"] is None and rec["why"].startswith("blocked_forward"):
                        st["block"] = rec["t"]
                    if st["block"] is not None and rec["t"] > st["block"] + 20.0:
                        # 0.1 m/s backwards along the corridor, like 11-27 (in 1 Hz steps)
                        steps = int(rec["t"] - st["block"] - 20.0) + 1
                        s.loc_offset = (-0.1 * steps, 0.0, 0.0)
                trace = run_virtual(sim, clock, 80.0, on_tick=on_tick, stop=lambda r: False)
                t_sus = next(r["t"] for r in trace if r["why"] == "loc_suspect")
                self.assertLess(t_sus - (st["block"] + 20.0), 4.0)
                after = [r for r in trace if r["t"] >= t_sus]
                self.assertTrue(all(r["why"] == "loc_suspect" and not r["health"] for r in after))
                # no forward after the stop (an in-place re-align turn may happen), nothing at all once suspect
                self.assertTrue(all(r["vx"] == 0.0 for r in trace if r["t"] >= st["block"]))
                self.assertTrue(all(r["vx"] == 0.0 and r["wz"] == 0.0 for r in after))
                self.assertEqual(sim.health.jumps, 0)       # never a pose_jump: only loc_suspect sees it
                # a new goal unlatches it (the operator has looked at the robot)
                sim.loc_offset = (0.0, 0.0, 0.0)
                self.assertIsNone(sim.set_goal(12.5, 0.7, None))
                clock.t += 0.05
                sim.tick()
                self.assertNotEqual(sim.record["why"], "loc_suspect")


# ---------------------------------------------------------------- the ROS node, faked
def _fake_ros():
    mods = {}

    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        mods[name] = m
        return m

    class Anything(object):
        def __init__(self, *a, **kw):
            self.__dict__.update(kw)

        def publish(self, msg):
            self.last = msg

    class Exc(Exception):
        pass

    subs = {}

    def subscriber(topic, _type, cb, queue_size=1):
        subs[topic] = cb

    params = {}
    mod("rospy", get_param=lambda name, default=None: params.get(name, default),
        Publisher=Anything, Subscriber=subscriber, loginfo=lambda *a: None, logwarn=lambda *a: None,
        logerr=lambda *a: None, logerr_throttle=lambda *a: None, is_shutdown=lambda: True,
        Duration=Anything, Time=Anything, ROSException=Exc, ServiceException=Exc,
        wait_for_service=lambda *a, **k: None, ServiceProxy=Anything, init_node=lambda *a: None)
    mod("tf2_ros", Buffer=Anything, TransformListener=Anything, TransformException=Exc)
    mod("geometry_msgs")
    mod("geometry_msgs.msg", PoseStamped=Anything, Twist=Anything)
    mod("nav_msgs")
    mod("nav_msgs.msg", Path=Anything)
    mod("nav_msgs.srv", GetPlan=Anything, GetPlanRequest=Anything)
    mod("sensor_msgs")
    mod("sensor_msgs.msg", LaserScan=Anything)
    mod("std_msgs")
    mod("std_msgs.msg", Empty=Anything, String=Anything)
    return mods, subs, params


class BridgeNodeLogTests(unittest.TestCase):
    """wk_hiking_bridge.Bridge.tick() with fake rospy/tf2: the jsonl carries loc_suspect."""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.mods, self.subs, params = _fake_ros()
        params.update({"~log_dir": self.dir, "~localization_check": "none"})
        self.saved = {k: sys.modules.get(k) for k in list(self.mods) + ["wk_hiking_bridge"]}
        sys.modules.update(self.mods)
        sys.modules.pop("wk_hiking_bridge", None)
        self.wb = importlib.import_module("wk_hiking_bridge")
        self.clock = [100.0]
        real_time = self.wb.time
        self.wb.time = types.SimpleNamespace(monotonic=lambda: self.clock[0], strftime=real_time.strftime,
                                             sleep=lambda s: None)

    def tearDown(self):
        for k, v in self.saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v
        shutil.rmtree(self.dir)

    def test_jsonl_records_loc_suspect_and_its_reset(self):
        bridge = self.wb.Bridge()
        pose = [1.0, 2.0, 0.0]
        bridge.pose = lambda: (tuple(pose), 0.05)

        def tick(n):
            for _ in range(n):
                bridge.scan_points, bridge.scan_at = [], self.clock[0]
                bridge.tick()
                self.clock[0] += 0.05
        tick(60)                                   # 3 s of zero (no goal): quiet, anchored
        for _ in range(10):                        # the map pose slides 0.5 m
            pose[0] += 0.05
            tick(1)
        tick(5)
        goal = types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="map"),
            pose=types.SimpleNamespace(position=types.SimpleNamespace(x=3.0, y=2.0, z=0.0),
                                       orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
        self.subs["/hiking_nav/goal"](goal)
        tick(2)
        bridge.log.close()
        lines = [json.loads(s) for s in open(bridge.log_path)]
        ticks = [r for r in lines if "seq" in r]
        self.assertTrue(all("loc_suspect" in r and "still_moved" in r for r in ticks))
        sus = [r for r in ticks if r["loc_suspect"]]
        self.assertTrue(sus)
        # no goal: latched, but a healthy zero (review 2026-11-30: an L1 into AUTO_NAV must work)
        self.assertEqual(sus[0]["why"], "loc_suspect_idle")
        self.assertTrue(sus[0]["health"])
        self.assertEqual((sus[0]["vx"], sus[0]["wz"]), (0.0, 0.0))
        self.assertGreaterEqual(sus[0]["loc_suspect_info"]["moved_m"], 0.3)
        self.assertTrue(all(r["session"] == bridge.encoder.session for r in ticks))
        events = [r["event"] for r in lines if "event" in r]
        self.assertEqual(events.count("loc_suspect"), 1)
        self.assertIn("loc_suspect_reset", events)
        self.assertFalse(ticks[-1]["loc_suspect"])
        self.assertNotEqual(ticks[-1]["why"], "loc_suspect")

    def _goal_msg(self, x, y):
        return types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="map"),
            pose=types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0),
                                       orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))

    def _slide_with(self, bridge, pose, sent):
        def tick(n):
            for _ in range(n):
                bridge.scan_points, bridge.scan_at = [], self.clock[0]
                bridge.tick()
                self.clock[0] += 0.05
        tick(60)
        for _ in range(10):
            pose[0] += 0.05
            tick(1)
        tick(5)
        return tick

    def test_latched_with_a_goal_holds_and_cancel_makes_it_an_idle_healthy_zero(self):
        bridge = self.wb.Bridge()
        pose = [1.0, 2.0, 0.0]
        bridge.pose = lambda: (tuple(pose), 0.05)
        sent = []
        bridge.send = True
        bridge.sock.close()
        bridge.sock = types.SimpleNamespace(sendto=lambda data, target: sent.append(json.loads(data)))
        self.subs["/hiking_nav/goal"](self._goal_msg(3.0, 2.0))
        tick = self._slide_with(bridge, pose, sent)      # no planner here: the goal stays "routing"
        self.assertEqual((sent[-1]["health"], sent[-1]["why"]), (False, "loc_suspect"))
        self.subs["/hiking_nav/cancel"](None)            # the patrol cancels on the operator's takeover
        tick(1)
        self.assertEqual((sent[-1]["health"], sent[-1]["why"], sent[-1]["vx"], sent[-1]["wz"]),
                         (True, "loc_suspect_idle", 0.0, 0.0))
        self.assertIsNotNone(bridge.health.loc_suspect)  # still latched until the next goal
        bridge.log.close()
        self.contract_packet = sent[-1]

    @unittest.skipUnless(AUTHOR_RUNTIME.is_dir(), "G1_AUTHOR_RUNTIME not set")
    def test_contract_the_author_accepts_L1_on_an_idle_latched_stream(self):
        # The cross-repo half: the packet above, through the real nav_input + manual_sequence.
        self.test_latched_with_a_goal_holds_and_cancel_makes_it_an_idle_healthy_zero()
        sys.path[:0] = [str(AUTHOR_RUNTIME), str(AUTHOR_RUNTIME.parent / "tests")]
        try:
            from manual_sequence import ManualSequence
            from nav_input import NavInput
            from test_manual_sequence import Clock
        finally:
            del sys.path[:2]
        packet = dict(self.contract_packet, t=100.0)
        sock = types.SimpleNamespace(setblocking=lambda f: None, queue=[(json.dumps(packet).encode(),
                                                                          ("127.0.0.1", 40000))])
        sock.recvfrom = lambda n: sock.queue.pop(0) if sock.queue else (_ for _ in ()).throw(BlockingIOError())
        nav = NavInput(47321, clock=lambda: 100.0, sock=sock)
        nav.poll()
        cmd = nav.command(100.0)
        self.assertTrue(cmd.ok, cmd)
        c = Clock(ManualSequence(nav_enabled=True)).hiking()
        c.tick(nav=cmd)
        d = c.tick(l1=True, nav=cmd)
        self.assertEqual((d.phase, d.rejection), ("AUTO_NAV", None))
        self.assertEqual((d.vx, d.wz), (0.0, 0.0))
        # and the old behaviour (health false with no goal) is what the author refused
        bad = dict(packet, health=False, why="loc_suspect", seq=packet["seq"] + 1)
        sock.queue.append((json.dumps(bad).encode(), ("127.0.0.1", 40000)))
        nav.poll()
        c2 = Clock(ManualSequence(nav_enabled=True)).hiking()
        c2.tick(nav=nav.command(100.0))
        d2 = c2.tick(l1=True, nav=nav.command(100.0))
        self.assertEqual(d2.phase, "MANUAL_HIKING")
        self.assertEqual(d2.rejection, "auto_nav_requires_fresh_nav:nav_unhealthy:loc_suspect")


if __name__ == "__main__":
    unittest.main()
