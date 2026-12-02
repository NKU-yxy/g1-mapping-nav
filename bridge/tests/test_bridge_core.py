"""Offline checks of the WK -> Hiking bridge logic (no ROS).

The closed-loop cases use a crude Hiking-like plant built only from what was
measured on our robot: forward 0.47-0.55 m/s for a 0.5 command, in-place
turns at 0.6 rad/s that coast ~7.85 deg after the stop command, plus heading
drift while walking straight and localization noise. It is NOT a dynamics
model; it checks that the turn -> straight -> settle logic converges instead
of oscillating, and that no combined forward+turn command is ever produced.
"""
import json
import math
from pathlib import Path
import random
import sys
import unittest

HERE = Path(__file__).resolve().parents[1]
RUNTIME = HERE / "reference"      # open stand-in for the controller's receiver
sys.path[:0] = [str(HERE), str(RUNTIME)]

from hiking_nav_core import (Clearance, CmdVelShaper, FollowerParams, HealthMonitor,  # noqa: E402
                             PacketEncoder, PathFollower, wrap)
from nav_input import NavInput, envelope  # noqa: E402

DT = 0.05


class Plant:
    def __init__(self, seed, x=0.0, y=0.0, yaw=0.0):
        rng = random.Random(seed)
        self.rng = rng
        self.x, self.y, self.yaw = x, y, yaw
        self.v, self.w = 0.0, 0.0
        self.v_gain = rng.uniform(0.94, 1.10)
        self.drift = rng.uniform(-0.035, 0.035)      # rad/s while walking
        self.lateral = rng.uniform(-0.03, 0.03)      # m/s while walking

    def step(self, vx, wz):
        self.v += (vx * self.v_gain - self.v) * DT / 0.4
        self.w += (wz - self.w) * DT / 0.23          # coast = 0.23 s * wz ~ 7.9 deg at 0.6
        walking = self.v > 0.05
        yaw_rate = self.w + (self.drift if walking else 0.0)
        self.yaw = wrap(self.yaw + yaw_rate * DT)
        lat = self.lateral if walking else 0.0
        self.x += (self.v * math.cos(self.yaw) - lat * math.sin(self.yaw)) * DT
        self.y += (self.v * math.sin(self.yaw) + lat * math.cos(self.yaw)) * DT

    def measured(self):
        return (self.x + self.rng.gauss(0, 0.02), self.y + self.rng.gauss(0, 0.02),
                wrap(self.yaw + self.rng.gauss(0, math.radians(0.5))))


def densify(points, step=0.05):
    out = []
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        out += [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(n)]
    return out + [points[-1]]


def drive(seed, path, goal, start_yaw=0.0, limit_s=180.0, blocked=lambda t, p: (True, True)):
    plant = Plant(seed, path[0][0], path[0][1], start_yaw)
    f = PathFollower()
    t, log = 0.0, []
    while t < limit_s:
        fwd, turn = blocked(t, plant)
        vx, wz, why = f.step(t, plant.measured(), path, goal, fwd, turn)
        assert not (vx != 0.0 and wz != 0.0), (t, vx, wz)
        out_vx, out_wz, reason = envelope(vx, wz)   # what the author would do
        assert reason is None and (out_vx, out_wz) == (vx, round(wz, 12) if abs(wz) >= 0.05 else 0.0) \
            or abs(wz) < 0.05, (vx, wz, out_vx, out_wz)
        plant.step(out_vx, out_wz)
        log.append((t, vx, wz, why, f.state))
        if why == "arrived":
            break
        t += DT
    return plant, f, t, log


class FollowerTests(unittest.TestCase):
    L_PATH = densify([(0.0, 0.0), (4.0, 0.0), (4.0, 3.0)])

    def test_l_shaped_route_converges_across_seeds(self):
        goal = (4.0, 3.0, math.pi / 2)
        worst = 0.0
        for seed in range(30):
            with self.subTest(seed=seed):
                plant, f, t, log = drive(seed, self.L_PATH, goal)
                self.assertEqual(log[-1][3], "arrived", (seed, t, f.state))
                pos_err = math.hypot(plant.x - 4.0, plant.y - 3.0)
                yaw_err = abs(wrap(plant.yaw - math.pi / 2))
                self.assertLess(pos_err, 0.40)
                self.assertLess(math.degrees(yaw_err), 14.0)
                self.assertLess(f.turns, 16)
                self.assertLess(t, 90.0)
                worst = max(worst, t)

    def test_turn_in_place_first_when_facing_away(self):
        path = densify([(0.0, 0.0), (0.0, 3.0)])
        plant, f, t, log = drive(1, path, (0.0, 3.0, None), start_yaw=0.0)
        first_motion = next(row for row in log if row[1] or row[2])
        self.assertEqual(first_motion[1], 0.0)
        self.assertGreater(first_motion[2], 0.0)  # left turn toward +y
        self.assertEqual(log[-1][3], "arrived")

    def test_every_motion_change_passes_through_settle(self):
        _plant, _f, _t, log = drive(3, self.L_PATH, (4.0, 3.0, math.pi / 2))
        prev = "zero"
        for _t2, vx, wz, why, _s in log:
            now = "fwd" if vx else ("turn" if wz else "zero")
            self.assertFalse(prev == "fwd" and now == "turn")
            self.assertFalse(prev == "turn" and now == "fwd")
            prev = now

    def test_forward_block_stops_and_waits_without_turning_into_it(self):
        def blocked(t, plant):
            return (t < 5.0 or t > 20.0), True
        _plant, _f, _t, log = drive(4, densify([(0.0, 0.0), (8.0, 0.0)]), (8.0, 0.0, None),
                                    blocked=blocked)
        during = [row for row in log if 5.1 < row[0] < 20.0]
        self.assertTrue(during)
        self.assertTrue(all(row[1] == 0.0 for row in during))
        self.assertEqual(log[-1][3], "arrived")

    def test_no_goal_or_no_path_is_zero(self):
        f = PathFollower()
        self.assertEqual(f.step(0.0, (0, 0, 0), [], None), (0.0, 0.0, "no_goal"))
        self.assertEqual(f.step(0.0, (0, 0, 0), [], (1, 0, None)), (0.0, 0.0, "no_path"))

    def test_parameters_are_checked(self):
        with self.assertRaises(KeyError):
            FollowerParams(lookahed_m=1.0)
        self.assertEqual(FollowerParams(settle_s=1.5).settle_s, 1.5)


class ShaperTests(unittest.TestCase):
    def test_teb_output_becomes_discrete_with_zero_gap(self):
        s = CmdVelShaper()
        self.assertEqual(s.step(0.0, 0.4, 0.0)[:2], (0.5, 0.0))
        self.assertEqual(s.step(0.05, 0.4, 0.8)[:2], (0.0, 0.0))   # switch -> zero first
        self.assertEqual(s.step(0.10, 0.4, 0.8)[:2], (0.0, 0.0))   # settle 0.5 s
        self.assertEqual(s.step(0.60, 0.4, 0.8)[:2], (0.0, 0.6))
        self.assertEqual(s.step(0.65, 0.0, -0.9)[:2], (0.0, 0.0))
        self.assertEqual(s.step(1.20, 0.0, -0.9)[:2], (0.0, -0.6))
        self.assertEqual(s.step(1.25, 0.05, 0.1)[:2], (0.0, 0.0))

    def test_blocked_forward_is_zero(self):
        s = CmdVelShaper()
        self.assertEqual(s.step(0.0, 0.4, 0.0, forward_clear=False)[:2], (0.0, 0.0))


class ClearanceTests(unittest.TestCase):
    def test_boxes(self):
        c = Clearance()
        self.assertEqual(c.evaluate([]), (True, True, None))
        self.assertEqual(c.evaluate([(0.2, 0.1)])[:2], (True, True))       # self hit ignored
        self.assertEqual(c.evaluate([(0.8, 0.2)])[:2], (False, True))
        self.assertEqual(c.evaluate([(0.8, 0.5)])[:2], (True, True))
        self.assertEqual(c.evaluate([(-0.35, 0.1)])[:2], (True, False))   # turn circle 0.4 m
        self.assertEqual(c.evaluate([(-0.45, 0.1)])[:2], (True, True))
        self.assertEqual(c.evaluate([(0.8, 0.25)], half_width=0.2)[:2], (True, True))
        self.assertEqual(c.evaluate([(float("inf"), 0.0)]), (True, True, None))

    def test_forward_zones_with_a_path(self):
        from hiking_nav_core import path_in_robot
        c = Clearance()
        straight = [(0.1 * k, 0.0) for k in range(30)]
        left = [(0.1 * k, 0.0) for k in range(8)] + [(0.8, 0.1 * k) for k in range(1, 20)]
        ahead = path_in_robot((0.0, 0.0, 0.0), straight, 2.0)
        turned = path_in_robot((0, 0, 0), left, 2.0)
        self.assertEqual(c.evaluate([(1.3, 0.0)])[:2], (True, True))            # no path: 1.0 m box
        self.assertEqual(c.evaluate([(0.9, 0.0)])[:2], (False, True))
        self.assertEqual(c.block, "near")
        self.assertEqual(c.evaluate([(1.3, 0.0)], path_ahead=ahead)[:2], (False, True))
        self.assertEqual(c.block, "path")
        self.assertEqual(c.evaluate([(1.6, 0.0)], path_ahead=ahead)[:2], (True, True))  # beyond 1.5
        self.assertEqual(c.evaluate([(1.2, -0.2)], path_ahead=turned)[:2], (True, True))  # behind the turn
        self.assertEqual(c.evaluate([(0.5, 0.3)], path_ahead=turned)[:2], (False, True))  # stopping distance
        self.assertEqual(c.block, "stop")
        self.assertEqual(c.evaluate([(1.3, 0.0), (0.5, 0.0)], path_ahead=ahead)[0], False)
        self.assertEqual(c.block, "stop")
        # robot frame: pose (1, 1, 90 deg) looking along +y of a path on x = 1
        up = [(1.0, 1.0 + 0.1 * k) for k in range(30)]
        rel = path_in_robot((1.0, 1.0, math.pi / 2), up, 1.0)
        self.assertAlmostEqual(rel[0][0], 0.0, places=6)
        self.assertAlmostEqual(rel[-1][0], 1.0, places=6)
        self.assertTrue(all(abs(y) < 1e-9 for _x, y in rel))
        self.assertEqual(path_in_robot((0, 0, 0), [], 1.0), [])


class HealthTests(unittest.TestCase):
    def test_reasons_in_priority_order(self):
        h = HealthMonitor()
        ok = dict(pose_age=0.05, scan_age=0.1, path_age=1.0, reloc_ok=True, reloc_age=0.5)
        self.assertIsNone(h.check(0.0, **ok))
        self.assertEqual(h.check(0.0, **dict(ok, pose_age=None)), "pose_stale")
        self.assertEqual(h.check(0.0, **dict(ok, pose_age=0.4)), "pose_stale")
        self.assertEqual(h.check(0.0, **dict(ok, reloc_ok=False)), "not_localized")
        self.assertEqual(h.check(0.0, **dict(ok, reloc_ok=None)), "not_localized")
        self.assertEqual(h.check(0.0, **dict(ok, reloc_age=5.0)), "not_localized")
        self.assertEqual(h.check(0.0, **dict(ok, scan_age=None)), "scan_stale")
        self.assertEqual(h.check(0.0, **dict(ok, path_age=4.0)), "path_stale")
        self.assertIsNone(h.check(0.0, **dict(ok, path_age=None), need_path=False))

    def test_pose_jump_holds_for_one_second(self):
        h = HealthMonitor()
        ok = dict(pose_age=0.05, scan_age=0.1, path_age=1.0, reloc_ok=True, reloc_age=0.5)
        h.pose_sample(0.00, (0.0, 0.0, 0.0))
        h.pose_sample(0.05, (0.025, 0.0, 0.0))           # walking: fine
        self.assertIsNone(h.check(0.05, **ok))
        h.pose_sample(0.10, (0.60, 0.0, 0.0))            # relocalization jump
        self.assertEqual(h.check(0.10, **ok), "pose_jump")
        self.assertEqual(h.check(1.05, **ok), "pose_jump")
        self.assertIsNone(h.check(1.11, **ok))
        h.pose_sample(1.10, (0.60, 0.0, 0.0))            # normal 20 Hz cadence again
        h.pose_sample(1.15, (0.60, 0.0, math.radians(15)))
        self.assertEqual(h.check(1.15, **ok), "pose_jump")
        self.assertEqual(h.jumps, 2)


class EndToEndPacketTests(unittest.TestCase):
    """The bridge encoder and the author receiver agree on the wire format."""

    class Sock:
        def __init__(self):
            self.q = []

        def setblocking(self, flag):
            pass

        def recvfrom(self, n):
            if not self.q:
                raise BlockingIOError()
            return self.q.pop(0), ("127.0.0.1", 9)

    def test_encoder_packets_are_accepted(self):
        now = [10.0]
        clock = lambda: now[0]
        enc, sock = PacketEncoder(clock=clock), self.Sock()
        nav = NavInput(47321, clock=clock, sock=sock)
        for vx, wz, health, why, expect in ((0.5, 0.0, True, "straight", (True, 0.5, 0.0)),
                                            (0.0, -0.6, True, "turn", (True, 0.0, -0.6)),
                                            (0.0, 0.0, False, "pose_jump", (False, 0.0, 0.0)),
                                            (0.0, 0.0, True, "x" * 40, (True, 0.0, 0.0))):
            sock.q.append(enc.encode(vx, wz, health, why))
            now[0] += 0.05
            nav.poll()
            cmd = nav.command(now[0])
            self.assertEqual((cmd.ok, cmd.vx, cmd.wz), expect, why)
        self.assertEqual(nav.received, 4)
        self.assertEqual(sum(nav.rejected.values()), 0)
        self.assertLessEqual(len(enc.encode(0.5, 0.0, True, "straight")), 512)
        json.loads(enc.encode(0.5, 0.0, True, "straight"))


if __name__ == "__main__":
    unittest.main()
