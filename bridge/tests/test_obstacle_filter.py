"""obstacle_filter on ray-cast MID-360-like clouds (no ROS, no real recordings).

The lidar is 1.17 m above a flat floor, looks from -52 to +7 deg (inverted MID-360) with
6 700 random rays per frame (/body_cloud keeps every third point), 1.5 cm range noise, and leans like the robot does.
"""
import math
from pathlib import Path
import sys
import time
import unittest

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))

from hiking_nav_core import Clearance, PathFollower  # noqa: E402
from obstacle_filter import ANGLE_INCREMENT, ANGLE_MIN, BEAMS, FilterParams, ObstacleFilter  # noqa: E402


def rot(yaw, pitch, roll=0.0):
    cy, sy, cp, sp, cr, sr = (math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch),
                              math.cos(roll), math.sin(roll))
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


class World(object):
    """Boxes (x0, y0, z0, x1, y1, z1) in a 10 x 8 m room; z is height above the floor."""

    def __init__(self, boxes=(), height=1.17, floor_z=-1.17, seed=0, slope=0.0, rays=6700):
        self.boxes = list(boxes)
        self.h, self.floor_z, self.slope, self.rays = height, floor_z, slope, rays
        self.rng = np.random.default_rng(seed)

    def cloud(self, x=0.0, y=0.0, yaw=0.0, pitch=0.0, roll=0.0):
        n = self.rays
        az = self.rng.uniform(-math.pi, math.pi, n)
        el = np.radians(self.rng.uniform(-52, 7, n))
        d_base = np.column_stack((np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)))
        R = rot(yaw, pitch, roll)
        d = d_base @ R.T
        o = np.array([x, y, self.h + self.slope * x])
        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.where(d[:, 2] - self.slope * d[:, 0] < 0,
                         -(o[2] - self.slope * o[0]) / (d[:, 2] - self.slope * d[:, 0]), np.inf)
            for axis, v in ((0, 6.0), (0, -4.0), (1, 4.0), (1, -4.0)):
                w = (v - o[axis]) / d[:, axis]
                t = np.where((w > 0) & (w < t), w, t)
            for b in self.boxes:
                lo, hi = (np.array(b[:3]) - o) / d, (np.array(b[3:]) - o) / d
                a, c = np.minimum(lo, hi).max(axis=1), np.maximum(lo, hi).min(axis=1)
                t = np.where((a <= c) & (a > 0) & (a < t), a, t)
        t = t + self.rng.normal(0, 0.015, n)
        return d_base * t[:, None], R, np.array([x, y, o[2] + self.floor_z])


def nearest(result, deg=12.0):
    """Closest range within +-deg of straight ahead."""
    a = ANGLE_MIN + (np.arange(BEAMS) + 0.5) * ANGLE_INCREMENT
    return float(result.ranges[np.abs(a) <= math.radians(deg)].min())


def run(world, frames=6, f=None, t0=0.0, **pose):
    f = f or ObstacleFilter()
    for k in range(frames):
        out = f.update(t0 + 0.1 * k, *world.cloud(**pose))
    return out, f


def scan_points(result):
    """As the bridge sees /scan: (x, y) in the robot frame."""
    a = ANGLE_MIN + (np.arange(BEAMS) + 0.5) * ANGLE_INCREMENT
    m = np.isfinite(result.ranges) & (result.ranges < 5.0)
    return list(zip(result.ranges[m] * np.cos(a[m]), result.ranges[m] * np.sin(a[m])))


def old_scan(xyz):
    """The previous rule: body-frame band -1.0 .. 0.15 m."""
    m = (xyz[:, 2] >= -1.0) & (xyz[:, 2] <= 0.15) & (xyz[:, 0] > 0.3) & (np.abs(xyz[:, 1]) < 0.3)
    return float(np.hypot(xyz[m, 0], xyz[m, 1]).min())


PERSON = (1.9, -0.2, 0.0, 2.2, 0.2, 1.7)
CARTON_20 = (1.5, -0.1, 0.0, 1.7, 0.1, 0.20)


class HeightTests(unittest.TestCase):
    def test_leaning_over_an_empty_floor(self):
        w = World()
        for pitch in (0, 3, 6, 9):
            out, f = run(w, pitch=math.radians(pitch))
            self.assertGreater(nearest(out), 5.5, pitch)       # only the wall 6 m ahead
            self.assertEqual(f.floor.state, "fit")
            self.assertAlmostEqual(out.status["lidar_height_m"], 1.17, delta=0.02)
        # the same cloud with the old rule: the floor is an obstacle within 2 m
        self.assertLess(old_scan(w.cloud(pitch=math.radians(6.5))[0]), 2.0)

    def test_cables_and_floor_steps_are_ignored(self):
        boxes = [(1.2, -2.0, 0.0, 1.22, 2.0, 0.015),          # a cable across the way
                 (1.6, -2.0, 0.0, 1.75, 2.0, 0.05),           # a cable cover
                 (2.2, -1.0, 0.0, 3.2, 1.0, 0.03)]            # a mat / a raised floor tile
        for pitch in (0, 6):
            out, _f = run(World(boxes), pitch=math.radians(pitch))
            self.assertGreater(nearest(out), 5.5, pitch)

    def test_a_sagging_cable_at_20_cm_has_no_volume(self):
        boxes = [(1.5, -1.0 + 0.1 * k, 0.15 + 0.005 * k, 1.515, -0.9 + 0.1 * k, 0.165 + 0.005 * k)
                 for k in range(20)]
        out, _f = run(World(boxes, rays=20000))
        self.assertGreater(nearest(out), 5.5)

    def test_people_and_furniture_always_count(self):
        for name, box, at in (("person", PERSON, 1.9), ("pole 5 cm", (2.0, -0.025, 0, 2.05, 0.025, 1.2), 2.0),
                              ("box 35 cm", (2.0, -0.2, 0, 2.4, 0.2, 0.35), 2.0),
                              ("table top", (1.5, -0.6, 0.70, 2.3, 0.6, 0.74), 1.5)):
            for pitch in (0, 6):
                out, _f = run(World([box]), pitch=math.radians(pitch))
                self.assertAlmostEqual(nearest(out), at, delta=0.12, msg="%s %d" % (name, pitch))

    def test_something_hanging_above_the_head_is_ignored(self):
        out, _f = run(World([(1.5, -0.5, 1.55, 2.0, 0.5, 1.8)]), pitch=math.radians(-6))
        self.assertGreater(nearest(out), 5.5)

    def test_low_things_need_volume(self):
        out, _f = run(World([CARTON_20]))
        self.assertAlmostEqual(nearest(out), 1.5, delta=0.12)
        out, _f = run(World([(1.5, -1.0, 0, 1.52, 1.0, 0.25)]))       # a board on edge
        self.assertAlmostEqual(nearest(out), 1.5, delta=0.12)
        out, _f = run(World([(1.5, -0.04, 0, 1.58, 0.04, 0.25)]))     # a bottle
        self.assertGreater(nearest(out), 5.5)
        out, _f = run(World([(1.5, -0.9, 0, 2.0, 0.9, 0.22)]))        # a person lying down
        self.assertAlmostEqual(nearest(out), 1.5, delta=0.12)

    def test_sloping_map_and_other_lidar_height(self):
        out, f = run(World([CARTON_20], slope=0.01, height=1.10))
        self.assertAlmostEqual(nearest(out), 1.5, delta=0.12)
        self.assertEqual(f.floor.state, "fit")
        out, _f = run(World(slope=0.02, height=1.25), pitch=math.radians(5))
        self.assertGreater(nearest(out), 5.5)

    def test_a_platform_does_not_become_the_floor(self):
        platform = (1.0, -3.9, 0.0, 5.9, 3.9, 0.18)
        out, f = run(World([platform]))
        self.assertAlmostEqual(out.status["lidar_height_m"], 1.17, delta=0.03)
        self.assertAlmostEqual(nearest(out), 1.0, delta=0.15)


class NearWallTests(unittest.TestCase):
    """The whole chain: cloud -> filter -> Clearance -> follower, turning beside a wall."""

    def turns(self, wall, count=20):
        done = 0
        for s in range(count):
            off = float(np.random.default_rng(s).uniform(0, 0.1))      # wall against the 10 cm grid
            world = World([(-4, wall + off, 0, 6, wall + off + 0.1, 1.8)], seed=100 * s)
            f, c, follower = ObstacleFilter(), Clearance(), PathFollower()
            goal, yaw, now, why = (off, off, math.pi / 2), 0.0, 0.0, None
            for k in range(200):                                       # 10 s at 20 Hz, scan at 10 Hz
                if k % 2 == 0:
                    points = scan_points(f.update(now, *world.cloud(x=off, y=off, yaw=yaw)))
                if k >= 10:
                    _fwd, turn, _near = c.evaluate(points)
                    _vx, wz, why = follower.step(now, (off, off, yaw), [goal[:2]], goal, True, turn)
                    if why in ("blocked_turn", "arrived"):
                        break
                    yaw += 0.05 * wz
                now += 0.05
            done += why == "arrived"
        return done / float(count)

    def test_a_turn_beside_a_wall_is_not_interrupted(self):
        self.assertEqual(self.turns(0.50), 1.0)
        rate = self.turns(0.45)
        print("\n  turns 0.45 m from a wall: %.0f %% without a stop" % (100 * rate))
        self.assertGreaterEqual(rate, 0.8)
        self.assertEqual(self.turns(0.35), 0.0)                        # too close: never turns


class TimeTests(unittest.TestCase):
    def test_one_bad_frame_is_not_an_obstacle(self):
        w, f = World(), ObstacleFilter()
        run(w, f=f)
        xyz, R, t = w.cloud()
        ghost = np.column_stack((np.full(40, 1.2), np.linspace(-0.1, 0.1, 40), np.linspace(-0.6, -0.2, 40)))
        out = f.update(0.6, np.vstack((xyz, ghost)), R, t)
        self.assertGreater(nearest(out), 5.5)
        for k in range(4):
            self.assertGreater(nearest(f.update(0.7 + 0.1 * k, *w.cloud())), 5.5)

    def test_a_person_stepping_in_is_seen_in_the_second_frame(self):
        empty, busy, f = World(), World([PERSON]), ObstacleFilter()
        run(empty, f=f)
        self.assertGreater(nearest(f.update(0.6, *busy.cloud())), 5.5)
        self.assertLess(nearest(f.update(0.7, *busy.cloud())), 2.1)

    def test_a_walking_person_is_tracked_and_leaves_no_trail(self):
        f = ObstacleFilter()
        for k in range(30):                                   # 1.5 m/s towards the robot
            x = 5.0 - 0.15 * k
            if x < 0.9:
                break
            out = f.update(0.1 * k, *World([(x, -0.2, 0, x + 0.3, 0.2, 1.7)], seed=k).cloud())
            if k >= 2:
                self.assertLess(nearest(out), x + 0.25, k)
        for m in range(4):
            out = f.update(0.1 * (k + m), *World(seed=99 + m).cloud())
        self.assertGreater(nearest(out), 5.5)

    def test_a_fast_approaching_person_is_never_missed(self):
        for period, speeds in ((0.1, (2.0, 2.5, 3.0)), (0.2, (1.0, 1.5, 2.0, 2.5))):
            for v in speeds:
                for seed in range(4):
                    f = ObstacleFilter()
                    run(World(seed=500 + seed), f=f)
                    for k in range(60):
                        x = 4.5 - v * period * k
                        if x < 0.8:
                            break
                        box = (x, -0.2, 0, x + 0.3, 0.2, 1.7)
                        out = f.update(0.6 + period * k, *World([box], seed=1000 * seed + k).cloud())
                        if k >= 3:
                            self.assertLess(nearest(out), x + 0.35, (period, v, seed, k))

    def test_a_low_box_is_remembered_below_the_field_of_view(self):
        w, f = World([CARTON_20]), ObstacleFilter()
        run(w, frames=10, f=f)
        t = 1.0
        for k in range(21):                                    # walk up to 0.5 m from it
            out = f.update(t, *w.cloud(x=0.05 * k))
            t += 0.1
            self.assertAlmostEqual(nearest(out, 8.0), 1.5 - 0.05 * k, delta=0.15, msg=str(k))
        self.assertGreater(out.status["memory_cells"], 0)
        # Standing in front of it for a minute: the way never becomes "clear".
        ahead = [(0.1 * k, 0.0) for k in range(25)]
        for _ in range(600):
            out = f.update(t, *w.cloud(x=1.0))
            t += 0.1
            self.assertFalse(Clearance().evaluate(scan_points(out), path_ahead=ahead)[0], t)
        f.forget()                                             # somebody looked and says it is gone
        for _ in range(3):
            out = f.update(t, *w.cloud(x=1.0))
            t += 0.1
        self.assertGreater(nearest(out, 8.0), 4.5)

    def test_a_hidden_low_box_is_forgotten_after_memory_s_at_a_distance(self):
        f = ObstacleFilter()
        run(World([CARTON_20]), frames=10, f=f)
        t, blind = 1.0, World()                                # something hides that spot
        for k in range(170):
            xyz, R, pos = blind.cloud()
            hidden = (xyz[:, 0] > 1.2) & (np.abs(xyz[:, 1]) < 0.5) & (xyz[:, 2] < -0.5)
            out = f.update(t, xyz[~hidden], R, pos)
            t += 0.1
            if k == 100:
                self.assertLess(nearest(out, 4.0), 1.7)
        self.assertGreater(nearest(out), 5.5)

    def test_a_removed_low_box_is_forgotten_once_the_floor_is_seen(self):
        f = ObstacleFilter()
        run(World([CARTON_20]), frames=10, f=f)
        t = 1.0
        for k in range(15):
            out = f.update(t, *World(seed=k).cloud())
            t += 0.1
        self.assertGreater(nearest(out), 5.5)

    def test_own_hands_leave_no_trail(self):
        f, t = ObstacleFilter(), 0.0
        for k in range(30):                                    # 0.5 m/s, hands 0.4 m ahead at 0.65 m
            x = 0.05 * k
            xyz, R, pos = World(seed=k).cloud(x=x)
            hands = np.array([[0.40, s * 0.2, -0.50] for s in (-1, 1)]).repeat(15, axis=0)
            hands = hands + np.random.default_rng(k).normal(0, 0.01, hands.shape)
            f.update(t, np.vstack((xyz, hands)), R, pos)
            t += 0.1
        for k in range(4):                                     # then the hands go down
            out = f.update(t, *World(seed=50 + k).cloud(x=1.45))
            t += 0.1
        self.assertGreater(float(out.ranges.min()), 2.0)

    def test_relocalization_starts_again(self):
        f = ObstacleFilter()
        run(World([PERSON]), f=f)
        xyz, R, t = World().cloud()
        out = f.update(1.0, xyz, R, t + np.array([5.0, 3.0, 0.4]))
        self.assertGreater(nearest(out), 5.5)
        self.assertEqual(out.status["floor"], "fit")

    def test_a_height_jump_of_the_localization_is_not_an_obstacle(self):
        for dz in (-0.25, -0.08, 0.08, 0.15, 0.25):
            w, f = World(), ObstacleFilter()
            run(w, f=f)
            for k in range(30):
                xyz, R, t = w.cloud()
                out = f.update(0.6 + 0.1 * k, xyz, R, t + np.array([0.0, 0.0, dz]))
                self.assertGreater(nearest(out), 5.5, (dz, k))
            self.assertEqual(out.status["memory_cells"], 0)

    def test_a_starved_cloud_is_refused(self):
        w, f = World([PERSON]), ObstacleFilter()
        run(w, f=f)
        xyz, R, t = w.cloud()
        for n in (0, 1, 300):
            with self.assertRaises(ValueError):
                f.update(0.6, xyz[:n], R, t)
        self.assertLess(nearest(f.update(0.7, xyz, R, t)), 2.1)

    def test_floor_age(self):
        w, f = World(), ObstacleFilter()
        out, _f = run(w, f=f)
        self.assertEqual(out.status["floor_age_s"], 0.0)
        for seen, first in ((f, 0.6), (ObstacleFilter(), 0.0)):      # lost / never found
            for k in range(61):
                xyz, R, t = w.cloud()
                out = seen.update(first + 0.1 * k, xyz[xyz[:, 2] > -0.95], R, t)
            self.assertAlmostEqual(out.status["floor_age_s"], 6.0, delta=0.15)

    def test_no_floor_in_view_uses_the_last_height(self):
        w, f = World([PERSON]), ObstacleFilter()
        run(w, f=f)
        for k in range(3):
            xyz, R, t = w.cloud()
            out = f.update(0.6 + 0.1 * k, xyz[xyz[:, 2] > -0.95], R, t)
        self.assertEqual(out.status["floor"], "held")
        self.assertAlmostEqual(nearest(out), 1.9, delta=0.12)

    def test_bearing_follows_the_robot_heading(self):
        w = World([(-0.2, 1.8, 0, 0.2, 2.1, 1.7)])              # a person on the map's left
        out, _f = run(w, yaw=math.pi / 2)
        self.assertAlmostEqual(nearest(out), 1.8, delta=0.12)

    def test_speed(self):
        w, f = World([PERSON, CARTON_20]), ObstacleFilter()
        clouds = [w.cloud(pitch=0.1) for _ in range(5)]
        t0 = time.perf_counter()
        for k in range(20):
            f.update(0.1 * k, *clouds[k % 5])
        ms = 50 * (time.perf_counter() - t0)
        print("\n  %.1f ms per 6 700-point frame on this machine" % ms)
        self.assertLess(ms, 60.0)

    def test_parameters_are_checked(self):
        with self.assertRaises(KeyError):
            FilterParams(lowm=0.1)


if __name__ == "__main__":
    unittest.main()
