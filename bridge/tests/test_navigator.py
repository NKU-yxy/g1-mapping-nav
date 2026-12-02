"""Offline checks of routing over stairs, passage crossing and detour rules (no ROS).

Uses the same crude Hiking-like plant as test_bridge_core.py (measured forward
speed and turn coast; heading drift and lateral creep while walking are
assumptions, +-2.0 deg/s and +-3 cm/s, NOT measured).
"""
import math
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parents[1]
RUNTIME = HERE / "reference"      # open stand-in for the controller's receiver
sys.path[:0] = [str(HERE), str(HERE / "tests"), str(RUNTIME)]

from hiking_nav_core import (Clear, Clearance, IcpTracker, Navigator, NavParams,  # noqa: E402
                             Passage, load_passages, path_deviation, path_in_robot, plan_route, wrap)
from nav_input import envelope  # noqa: E402
from test_bridge_core import DT, Plant, densify  # noqa: E402

# A floor (y < 0) and a platform (y > 2.6) joined only by 4 stairs between
# y = 0.5 and y = 1.62 (tread 0.28 m). a/b are 0.5 m clear of the risers.
STAIRS = Passage("stairs_A", "stairs", a=(0.0, 0.0), b=(0.0, 2.1), half_width=0.3)
STEP = Passage("step_B", "step", a=(6.0, 3.0), b=(7.0, 3.0), half_width=0.3)


def region(xy):
    if xy[1] < 0.3:
        return "floor"
    if xy[1] > 1.8 and xy[0] < 6.5:
        return "platform"
    if xy[1] > 1.8:
        return "annex"          # beyond the 8 cm step (painted occupied in the map)
    return None


def plan_len_world(a, b):
    ra, rb = region(a), region(b)
    if ra is None or ra != rb:
        return None
    return math.hypot(b[0] - a[0], b[1] - a[1])


def straight_plan(pose, target):
    if plan_len_world(pose[:2], target) is None:
        return []
    return densify([(pose[0], pose[1]), tuple(target)])


def obstacle_points(plant, centre, r=0.25):
    """Obstacle disc -> points in the robot frame, like a LaserScan in base_link."""
    out = []
    c, s = math.cos(plant.yaw), math.sin(plant.yaw)
    for k in range(24):
        ox = centre[0] + r * math.cos(2 * math.pi * k / 24) - plant.x
        oy = centre[1] + r * math.sin(2 * math.pi * k / 24) - plant.y
        out.append((c * ox + s * oy, -s * ox + c * oy))
    return out


def world_points(plant, points):
    """Fixed world points (a wall) -> robot frame."""
    c, s = math.cos(plant.yaw), math.sin(plant.yaw)
    return [(c * (x - plant.x) + s * (y - plant.y), -s * (x - plant.x) + c * (y - plant.y))
            for x, y in points]


def run(nav, plant, planner, limit_s=200.0, obstacle=lambda t: None, offer_every=1.0, static=None,
        walls=()):
    static = static or (lambda pose, target: straight_plan(pose, target))
    clearance = Clearance()
    t, next_plan, log = 0.0, 0.0, []
    while t < limit_s:
        route_req = nav.route_request(t)
        if route_req is not None:
            nav.set_route(route_req[0], plan_route((plant.x, plant.y), route_req[1][:2], nav.passages,
                                                   plan_len_world), t)
        req = nav.plan_request()
        if req is not None and t >= next_plan:
            pose = (plant.x, plant.y, plant.yaw)
            if req[4]:
                nav.offer_nominal(req[0], req[1], static(pose, req[2]))
            nav.offer_path(req[0], req[1], planner(t, pose, req[2]), t)
            next_plan = t + offer_every
        centre = obstacle(t)
        pts = ([] if centre is None else obstacle_points(plant, centre)) + world_points(plant, walls)
        fwd_path = nav.forward_path()     # same as the bridge tick: far zone along the plan
        ahead = [] if fwd_path is None else path_in_robot((plant.x, plant.y, plant.yaw), fwd_path,
                                                          clearance.forward_far_m + 0.5)
        fwd, turn, _ = clearance.evaluate(pts, path_ahead=ahead)
        fwd_high, _, _ = clearance.evaluate(pts, nav.clear_half_width())
        leg = nav.leg()
        vx, wz, why = nav.step(t, plant.measured(), Clear(fwd, turn, fwd_high))
        assert not (vx and wz), (t, vx, wz, why)
        out_vx, out_wz, reason = envelope(vx, wz)
        assert reason is None, (vx, wz)
        plant.step(out_vx, out_wz)
        log.append((t, vx, wz, why, None if leg is None else leg.kind, plant.x, plant.y, plant.yaw))
        if why == "arrived" or why.startswith("passage_drift") or why == "passage_entry_misaligned":
            # a hold must stay zero
            for _ in range(40):
                t += DT
                vx2, wz2, why2 = nav.step(t, plant.measured(), Clear(True, True, True))
                assert (vx2, wz2) == (0.0, 0.0), why2
            break
        t += DT
    return log


class PassageTests(unittest.TestCase):
    def test_geometry(self):
        self.assertAlmostEqual(STAIRS.length, 2.1)
        self.assertAlmostEqual(STAIRS.heading("a"), math.pi / 2)
        self.assertAlmostEqual(STAIRS.heading("b"), -math.pi / 2)
        self.assertEqual(tuple(round(v, 6) for v in STAIRS.pre_point("a")), (0.0, -1.0))
        self.assertEqual(tuple(round(v, 6) for v in STAIRS.pre_point("b")), (0.0, 3.1))
        along, cross = STAIRS.frame("a", (0.1, 1.0))
        self.assertAlmostEqual(along, 1.0)
        self.assertAlmostEqual(cross, -0.1)
        self.assertTrue(STAIRS.contains((0.0, 1.0)))
        self.assertFalse(STAIRS.contains((1.0, 1.0)))

    def test_file_validation(self):
        good = {"passages": [{"name": "s", "kind": "stairs", "a": [0, 0], "b": [0, 2]}]}
        self.assertEqual(load_passages(good)[0].name, "s")
        self.assertEqual(load_passages(None), [])
        for bad in ({"passages": [{"name": "s", "kind": "ramp", "a": [0, 0], "b": [0, 2]}]},
                    {"passages": [{"name": "s", "kind": "step", "a": [0, 0], "b": [0, 0.2]}]},
                    {"passages": [{"name": "s", "kind": "step", "a": [0, "x"], "b": [0, 2]}]},
                    {"passages": [{"name": "s", "kind": "step", "a": [0, 0], "b": [0, 2], "widht": 1}]},
                    {"passages": [dict(good["passages"][0]), dict(good["passages"][0])]},
                    {"stairs": []}):
            with self.assertRaises(ValueError):
                load_passages(bad)


class RouteTests(unittest.TestCase):
    def test_direct_beats_stairs(self):
        self.assertEqual(plan_route((0, -2), (3, -1), [STAIRS], plan_len_world), [])

    def test_up_and_down_the_stairs(self):
        self.assertEqual([(p.name, e) for p, e in plan_route((1, -2), (1, 3), [STAIRS], plan_len_world)],
                         [("stairs_A", "a")])
        self.assertEqual([(p.name, e) for p, e in plan_route((1, 3), (1, -2), [STAIRS], plan_len_world)],
                         [("stairs_A", "b")])

    def test_chain_of_two_passages_and_unreachable(self):
        route = plan_route((1, -2), (8, 3), [STAIRS, STEP], plan_len_world)
        self.assertEqual([(p.name, e) for p, e in route], [("stairs_A", "a"), ("step_B", "a")])
        self.assertIsNone(plan_route((1, -2), (1, 1.0), [STAIRS], plan_len_world))


class IcpTests(unittest.TestCase):
    def test_success_must_be_recent(self):
        icp = IcpTracker(ttl=3.0)
        self.assertEqual(icp.state(0.0), (False, None))
        icp.on_status(1.0, '{"v":1,"kind":"reloc","ok":true,"score":0.05}')
        self.assertEqual(icp.state(2.0), (True, 1.0))
        icp.on_status(2.0, '{"ok":false}')
        icp.on_status(3.0, '{"ok":false}')
        self.assertTrue(icp.state(3.9)[0])        # two failures tolerated
        self.assertFalse(icp.state(4.1)[0])       # third second without a match
        icp.on_status(4.2, "not json")
        icp.on_status(4.3, '{"ok":1}')
        self.assertEqual(icp.bad_msgs, 2)
        self.assertFalse(icp.state(4.3)[0])


class CrossingTests(unittest.TestCase):
    def test_goal_inside_a_passage_is_refused(self):
        nav = Navigator([STAIRS])
        self.assertEqual(nav.set_goal((0.0, 1.0, None)), "goal_in_passage:stairs_A")
        self.assertIsNone(nav.goal)

    def test_up_the_stairs_never_turns_on_them(self):
        outcomes = {"arrived": 0, "passage_drift": 0}
        worst_cross = 0.0
        for seed in range(40):
            with self.subTest(seed=seed):
                plant = Plant(seed, 1.5, -3.0, 0.0)
                nav = Navigator([STAIRS])
                nav.set_goal((1.0, 4.0, None))
                log = run(nav, plant, lambda t, pose, target: straight_plan(pose, target))
                last = log[-1][3]
                self.assertIn(last, outcomes, (seed, last, nav.status(log[-1][0])))
                outcomes[last] += 1
                in_passage = [row for row in log if row[4] == "passage"]
                self.assertTrue(in_passage)
                self.assertTrue(all(row[2] == 0.0 for row in in_passage))    # no turning
                for row in in_passage:
                    if row[1]:
                        worst_cross = max(worst_cross, abs(STAIRS.frame("a", row[5:7])[1]))
                if last == "arrived":
                    self.assertEqual(nav.crossings, 1)
                    self.assertLess(math.hypot(plant.x - 1.0, plant.y - 4.0), 0.45)
        # Report, do not hide: with the assumed drift some seeds must hold on the stairs.
        print("\n  stairs crossing over 40 seeds: %s, worst moving cross-track %.2f m"
              % (outcomes, worst_cross))
        self.assertGreaterEqual(outcomes["arrived"], 30)

    def test_down_the_stairs(self):
        plant = Plant(2, 0.5, 4.0, math.pi)
        nav = Navigator([STAIRS])
        nav.set_goal((0.5, -2.5, None))
        log = run(nav, plant, lambda t, pose, target: straight_plan(pose, target))
        self.assertEqual(log[-1][3], "arrived")
        self.assertEqual(nav.crossings, 1)

    def test_person_on_the_stairs_is_zero_then_continue(self):
        plant = Plant(5, 0.0, -2.0, math.pi / 2)
        nav = Navigator([STAIRS])
        nav.set_goal((0.0, 4.0, None))

        def person(t):
            leg = nav.leg()
            if leg is not None and leg.kind == "passage" and not hasattr(person, "t0"):
                person.t0 = t
            t0 = getattr(person, "t0", None)
            return (0.0, plant.y + 0.8) if t0 is not None and t < t0 + 6.0 else None
        log = run(nav, plant, lambda t, pose, target: straight_plan(pose, target), obstacle=person)
        blocked = [row for row in log if row[3] == "passage_blocked"]
        self.assertTrue(blocked)
        self.assertTrue(all(row[1] == 0.0 and row[2] == 0.0 for row in blocked))
        self.assertEqual(log[-1][3], "arrived")


class FlatOnlyTests(unittest.TestCase):
    """2026-11-27 scope: flat ground only, no passages file. The stairs are painted
    occupied, so a goal beyond them must be a zero-speed hold, never a crossing."""

    def test_goal_beyond_the_stairs_is_no_route_and_zero(self):
        nav = Navigator()                       # no passages registered
        nav.set_goal((1.0, 4.0, None))
        req = nav.route_request(0.0)
        route = plan_route((1.5, -3.0), req[1][:2], nav.passages, plan_len_world)
        self.assertIsNone(route)
        nav.set_route(req[0], route, 0.0)
        for t in (0.0, 1.0, 4.9):
            self.assertEqual(nav.step(t, (1.5, -3.0, 0.0), Clear(True, True, True)), (0.0, 0.0, "no_route"))
            self.assertIsNone(nav.route_request(t))     # retry only after route_retry_s
        self.assertIsNotNone(nav.route_request(5.0))
        self.assertFalse(nav.needs_scan_high())

    def test_flat_goal_uses_one_plan_leg(self):
        plant = Plant(11, 1.5, -3.0, 0.0)
        nav = Navigator()
        nav.set_goal((-2.0, -1.0, math.pi))
        log = run(nav, plant, lambda t, pose, target: straight_plan(pose, target))
        self.assertEqual(log[-1][3], "arrived")
        self.assertEqual(len(nav.legs), 1)
        self.assertEqual({row[4] for row in log}, {"plan"})


class DetourTests(unittest.TestCase):
    NOMINAL = densify([(0.0, 0.0), (8.0, 0.0)])

    @staticmethod
    def static(pose, target):
        route = DetourTests.NOMINAL
        i = min(range(len(route)), key=lambda k: math.hypot(route[k][0] - pose[0], route[k][1] - pose[1]))
        return [(pose[0], pose[1])] + route[i + 1:]

    @staticmethod
    def planner(lateral, present):
        detour = densify([(0.0, 0.0), (1.8, 0.0), (2.5, lateral), (3.5, lateral), (4.2, 0.0), (8.0, 0.0)])

        def plan(t, pose, target):
            route = detour if present(t) else DetourTests.NOMINAL
            i = min(range(len(route)), key=lambda k: math.hypot(route[k][0] - pose[0], route[k][1] - pose[1]))
            return [(pose[0], pose[1])] + route[i + 1:]
        return plan

    def test_static_obstacle_wait_then_detour_within_1m(self):
        plant = Plant(7, 0.0, 0.0, 0.0)
        nav = Navigator()
        nav.set_goal((8.0, 0.0, None))
        log = run(nav, plant, self.planner(0.75, lambda t: True), obstacle=lambda t: (3.0, 0.0), static=self.static)
        self.assertEqual(log[-1][3], "arrived", nav.status(log[-1][0]))
        self.assertGreaterEqual(nav.detours, 1)
        waits = [row[0] for row in log if row[3] == "blocked_forward"]
        self.assertTrue(waits)
        self.assertGreaterEqual(waits[-1] - waits[0], 2.9)   # waited before detouring
        self.assertTrue(all(math.hypot(r[5] - 3.0, r[6]) > 0.45 for r in log))  # never touched it

    def test_moving_person_is_waited_out_without_detour(self):
        plant = Plant(8, 0.0, 0.0, 0.0)
        nav = Navigator()
        nav.set_goal((8.0, 0.0, None))
        state = {}

        def person(t):
            if "t0" not in state and plant.x > 1.6:
                state["t0"] = t
            return (3.0, 0.0) if "t0" in state and t < state["t0"] + 2.0 else None
        log = run(nav, plant, self.planner(0.75, lambda t: person(t) is not None), obstacle=person, static=self.static)
        self.assertEqual(log[-1][3], "arrived")
        self.assertEqual(nav.detours, 0)
        self.assertLess(max(abs(r[6]) for r in log), 0.35)

    def test_detour_beyond_1m_is_refused_and_reported(self):
        plant = Plant(9, 0.0, 0.0, 0.0)
        nav = Navigator()
        nav.set_goal((8.0, 0.0, None))
        log = run(nav, plant, self.planner(1.4, lambda t: True), obstacle=lambda t: (3.0, 0.0), limit_s=90.0,
                  static=self.static)
        self.assertEqual(nav.detours, 0)
        self.assertLess(plant.x, 2.5)
        self.assertTrue(log[-1][3].startswith("blocked_long:"), log[-1][3])
        self.assertGreater(nav.last_dev, 1.0)

    def test_corridor_corner_wall_does_not_block(self):
        # Corridor along x turning left at x = 3. A heading box sees the wall
        # behind the corner while the path still turns away from it; the old
        # 1.0 m heading box held zero there in 11/20 seeds of a 1.2 m corridor.
        corner = densify([(0.0, -6.0), (3.0, -6.0), (3.0, -3.0)])

        def follow(t, pose, target):
            i = min(range(len(corner)), key=lambda k: math.hypot(corner[k][0] - pose[0], corner[k][1] - pose[1]))
            return [(pose[0], pose[1])] + corner[i + 1:]
        for width in (1.2, 1.6):
            hw = width / 2      # all at y - 6 so the corridor is "floor" for the routing stub
            wall = ([(3.0 + hw, -7.5 + 0.05 * k) for k in range(100)]
                    + [(3.0 - hw + 0.05 * k, -6.0 - hw) for k in range(int(width / 0.05) + 1)])
            for seed in range(20):
                plant = Plant(20 + seed, 0.0, -6.0, 0.0)
                nav = Navigator()
                nav.set_goal((3.0, -3.0, None))
                log = run(nav, plant, follow, static=lambda pose, target: corner, walls=wall, limit_s=90.0)
                end = log[-1][3]
                self.assertNotIn("blocked_forward", end, (width, seed))
                if width >= 1.6:
                    self.assertEqual(end, "arrived", (width, seed))
                # 1.2 m: 2/20 seeds creep within turn_r (0.4 m) of the side wall
                # near the goal and cannot turn (blocked_turn) - open question.

    def test_person_walking_towards_the_robot_is_seen_at_1_5_m(self):
        plant = Plant(12, 0.0, 0.0, 0.0)
        nav = Navigator()
        nav.set_goal((8.0, 0.0, None))
        seen = {}

        def person(t):           # walks along the path towards the robot at 1.2 m/s
            x = 6.0 - 1.2 * t
            gap = x - 0.25 - plant.x
            if gap <= 1.5 and "gap" not in seen:
                seen["gap"] = gap
            return (max(x, plant.x + 0.9), 0.0)   # stops 0.65 m in front of the robot
        log = run(nav, plant, lambda t, pose, target: straight_plan(pose, target)
                  if plan_len_world(pose[:2], target) is not None else [], obstacle=person, limit_s=8.0,
                  static=lambda pose, target: densify([(pose[0], pose[1]), tuple(target)]))
        first_block = next(r for r in log if r[3] == "blocked_forward")
        gap_at_block = (6.0 - 1.2 * first_block[0]) - 0.25 - first_block[5]
        self.assertGreater(gap_at_block, 1.1)            # the 1.0 m box alone would be later
        self.assertLessEqual(gap_at_block, 1.5 + 0.1)

    def test_deviation_measure(self):
        bump = densify([(0.0, 0.0), (2.0, 0.0), (3.0, 0.8), (4.0, 0.0), (8.0, 0.0)])
        self.assertAlmostEqual(path_deviation(bump, self.NOMINAL), 0.8, delta=0.05)
        self.assertAlmostEqual(path_deviation(self.NOMINAL, self.NOMINAL), 0.0)
        start_off = [(0.0, 0.5)] + self.NOMINAL[5:]
        self.assertAlmostEqual(path_deviation(start_off, self.NOMINAL, skip_m=1.0), 0.0)


class ParamTests(unittest.TestCase):
    def test_unknown_parameter(self):
        with self.assertRaises(KeyError):
            NavParams(detour_wait=3)
        self.assertEqual(NavParams(entry_retries=1).entry_retries, 1)


if __name__ == "__main__":
    unittest.main()
