"""Arrival accuracy of PathFollower on a plant fitted to the field logs of 2026-12-02.

Fitted to 117 stops and 59 turns of two runs (MAP_301), see docs/field-notes.md:
  * forward: hardly any motion for the first 0.2 s of a command, then 0.5 m/s. After the stop
    it still travels 0.27 +- 0.05 m (0.31 +- 0.07 m after >= 0.5 s of walking); commands
    shorter than 0.15 s move 0.1 +- 0.08 m.
  * turn: dead time, then a slow rise; after the stop 0.16 s x the rate, +- 2.4 deg. Turning
    in place also shifts the robot, about 0.22 m per 100 deg.
  * localization noise 1 cm and 0.5 deg. Heading drift while walking (+-2 deg/s) is ASSUMED.
It says what the decision logic can reach with such a robot, NOT what the robot will do.
"""
import math
from pathlib import Path
import random
import sys
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE / "tests")]

from hiking_nav_core import FollowerParams, PathFollower, wrap  # noqa: E402
from test_bridge_core import densify  # noqa: E402

DT = 0.05


class FieldPlant(object):
    def __init__(self, seed, x, y, yaw):
        self.rng = random.Random(seed)
        self.x, self.y, self.yaw = x, y, yaw
        self.on = 0.0            # how long the current command has been on
        self.kind = None
        self.rate = 0.0
        self.glide = 0.0         # metres still to travel after a stop
        self.swing = 0.0         # radians still to turn after a stop
        self.drift = self.rng.uniform(-0.035, 0.035)

    def measured(self):
        g = self.rng.gauss
        return (self.x + g(0, 0.01), self.y + g(0, 0.01), wrap(self.yaw + g(0, math.radians(0.5))))

    def _forward(self, d):
        self.x += d * math.cos(self.yaw)
        self.y += d * math.sin(self.yaw)

    def _turn(self, d):
        self.yaw = wrap(self.yaw + d)
        self._shift(0.22 * abs(d) / math.radians(100.0))

    def _shift(self, d):
        self.x += d * math.cos(self.shift_dir)
        self.y += d * math.sin(self.shift_dir)

    def step(self, vx, wz):
        kind = "fwd" if vx else "turn" if wz else None
        if kind != self.kind:
            g = self.rng.gauss
            if self.kind == "fwd":
                mean, sd = (0.10, 0.08) if self.on < 0.15 else (0.27, 0.05) if self.on < 0.5 else (0.31, 0.07)
                self.glide = max(0.0, g(mean, sd))
            elif self.kind == "turn":
                self.swing = 0.16 * self.rate + (g(0, math.radians(2.4)) if abs(self.rate) > 0.15 else 0.0)
            if kind == "turn":
                self.shift_dir = self.rng.uniform(-math.pi, math.pi)
            self.kind, self.on, self.rate = kind, 0.0, 0.0
        if kind == "fwd":
            if self.on >= 0.2:
                self._forward(0.5 * DT)
                self.yaw = wrap(self.yaw + self.drift * DT)
        elif kind == "turn":
            if self.on >= 0.3:
                self.rate += (0.95 * wz - self.rate) * DT / 0.35
            self._turn(self.rate * DT)
        else:
            self._forward(0.15 * self.glide)     # spread over about a second
            self.glide *= 0.85
            if self.swing:
                self._turn(0.3 * self.swing)
                self.swing *= 0.7
        self.on += DT


def drive(seed, distance, off_deg, goal_yaw=None, precise=True, limit_s=120.0):
    goal = (distance, 0.0, goal_yaw)
    path = densify([(0.0, 0.0), (distance, 0.0)])
    plant = FieldPlant(seed, 0.0, 0.0, math.radians(off_deg))
    f = PathFollower()
    if not precise:
        f.reset(goal_tol=0.25)               # the leg tolerance of the old arrival rule
    t = 0.0
    while t < limit_s:
        vx, wz, why = f.step(t, plant.measured(), path, goal)
        assert not (vx and wz)
        plant.step(vx, wz)
        t += DT
        if why == "arrived":
            break
    for _ in range(40):
        plant.step(0.0, 0.0)
    return math.hypot(plant.x - distance, plant.y), t, why, f, plant


def stats(runs):
    err = sorted(r[0] for r in runs)
    n = len(err)
    return {"median": err[n // 2], "p90": err[int(0.9 * n)], "max": err[-1],
            "5cm": sum(e <= 0.05 for e in err) / float(n), "10cm": sum(e <= 0.10 for e in err) / float(n),
            "time": sorted(r[1] for r in runs)[n // 2]}


class FinalApproachTests(unittest.TestCase):
    CASES = [(seed, 1.0 + (seed % 7) * 0.5, -60 + (seed * 37) % 120) for seed in range(300)]

    def test_arrival_error_against_the_old_rule(self):
        new = [drive(*case) for case in self.CASES]
        old = [drive(*case, precise=False) for case in self.CASES]
        self.assertTrue(all(r[2] == "arrived" for r in new))
        a, b = stats(old), stats(new)
        for name, s in (("old", a), ("new", b)):
            print("\n  %s: median %.0f mm, p90 %.0f mm, max %.0f mm, <=5 cm %.0f %%, <=10 cm %.0f %%, %.0f s"
                  % (name, 1e3 * s["median"], 1e3 * s["p90"], 1e3 * s["max"], 100 * s["5cm"],
                     100 * s["10cm"], s["time"]), end="")
        self.assertLess(b["median"], a["median"])
        self.assertLessEqual(b["p90"], 0.12)
        self.assertGreaterEqual(b["10cm"], 0.85)

    def test_short_goals_terminate(self):
        for seed in range(120):
            distance = 0.05 + 0.05 * (seed % 14)
            err, t, why, f, _plant = drive(seed, distance, -170 + (seed * 53) % 340)
            self.assertEqual(why, "arrived", (seed, distance))
            self.assertLessEqual(f.corrections, 2)
            self.assertLess(err, 0.35, (seed, distance))

    def test_goal_yaw_is_still_reached(self):
        for seed in range(40):
            _err, _t, why, _f, plant = drive(seed, 2.0, 0.0, goal_yaw=math.pi / 2)
            self.assertEqual(why, "arrived")
            self.assertLess(abs(math.degrees(wrap(plant.yaw - math.pi / 2))), 14.0)

    def test_small_turns_are_not_cut_short(self):
        # Before 2026-12-02 a 13 deg turn was stopped after 5-8 deg and then repeated.
        left = []
        for seed in range(100):
            plant, f, t = FieldPlant(seed, 0.0, 0.0, math.radians(14.0)), PathFollower(), 0.0
            path = densify([(0.0, 0.0), (3.0, 0.0)])
            while not (f.turns == 1 and f.state == "SETTLE" and t - f.state_at > 0.9) and t < 12.0:
                vx, wz, _why = f.step(t, plant.measured(), path, (3.0, 0.0, None))
                plant.step(vx, wz)
                t += DT
            left.append(abs(math.degrees(plant.yaw)))
        self.assertLess(sorted(left)[50], 4.0)

    def test_one_bad_scan_does_not_end_a_turn_but_two_do(self):
        def turn(blocked_ticks):
            f, t, whys = PathFollower(), 0.0, []
            for k in range(60):                          # 1 s settle, then turning
                clear = not 30 <= k < 30 + blocked_ticks
                whys.append(f.step(t, (0.0, 0.0, 0.0), [(0.0, 3.0)], (0.0, 3.0, None), True, clear)[2])
                t += DT
            return whys
        self.assertEqual(turn(0)[29:], ["turn"] * 31)
        self.assertEqual(turn(3)[29:], ["turn"] * 31)    # one 10 Hz scan, with jitter
        self.assertEqual(turn(4)[33], "blocked_turn")    # 0.15 s later
        f = PathFollower()                               # starting needs a clear scan right now
        for k in range(40):
            why = f.step(DT * k, (0.0, 0.0, 0.0), [(0.0, 3.0)], (0.0, 3.0, None), True, False)[2]
        self.assertEqual((why, f.turns), ("blocked_turn", 0))

    def test_no_shortcut_round_a_corner(self):
        # 0.5 m from the goal as the crow flies, but the path still goes round a wall
        f = PathFollower()
        path = densify([(0.0, 0.0), (1.0, 0.0), (1.0, 0.5), (0.0, 0.5)])
        f.step(0.0, (0.0, 0.0, 0.0), path, (0.0, 0.5, None))
        self.assertFalse(f.run_in)

    def test_an_obstacle_stops_the_run_in(self):
        f, path = PathFollower(), densify([(0.0, 0.0), (3.0, 0.0)])
        goal, pose, t = (3.0, 0.0, None), (2.55, 0.0, 0.0), 0.0
        while f.step(t, pose, path, goal)[2] != "straight":
            t += DT
            self.assertLess(t, 5.0)
        self.assertTrue(f.run_in)
        self.assertEqual(f.step(t + DT, pose, path, goal, forward_clear=False), (0.0, 0.0, "blocked_forward"))

    def test_intermediate_legs_keep_the_old_rule(self):
        f = PathFollower()
        f.reset(goal_tol=0.3)
        f.step(0.0, (2.5, 0.0, 0.0), densify([(0.0, 0.0), (3.0, 0.0)]), (3.0, 0.0, None))
        self.assertFalse(f.precise or f.run_in)

    def test_parameters_can_be_overridden(self):
        self.assertEqual(FollowerParams(coast_m=0.2).coast_m, 0.2)


if __name__ == "__main__":
    unittest.main()
