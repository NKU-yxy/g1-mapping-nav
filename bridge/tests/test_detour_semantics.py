"""'Detour if it fits within 1 m, otherwise hold zero' - scenario checks on tools/nav_sim.py.

Runs the REAL Navigator / PathFollower / Clearance / HealthMonitor wired like
wk_hiking_bridge.tick(), with the costmap stand-in (ObstacleLayer: scan marks
<= 3.0 m, raytrace clears <= 3.5 m, as config/move_base_overrides.yaml) and a
seeded Hiking stand-in (speed gain, heading drift, lateral creep, localization
noise: ASSUMED values, see nav_sim.py). 20 seeds per scenario. These are
behaviour checks of the bridge rules, not robot predictions.

  (a)  a box that can be passed within 1 m -> wait >= 3 s, detour, rejoined, arrive <= 0.25 m;
       a person stepping onto the detour path -> the forward zones still stop the robot
  (b)  corridor blocked, or the only way round leaves the route by > 1 m -> zero speed for
       good: never forward again after the first stop, < 0.3 m coast, at most a small in-place
       re-align turn; blocked_long 60 s after the last motion (150 s hold, V4 case 3)
  (c)  a person standing on the route for < 3 s -> stop only, no detour, resume by itself
  (d)  ghost cells left in the live costmap -> no no_route, no long way round, no stall

Every run also checks: never forward + turn together, never forward with a scan
point inside the 0.6 m stop box, never closer than 0.35 m to any obstacle (body
centre to surface), health true throughout (no path_stale), no loc_suspect.
"""
import math
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE / "tools")]

from hiking_nav_core import path_deviation  # noqa: E402
from nav_sim import Box, Disc, Grid, SimBridge, VirtualClock, run_virtual  # noqa: E402

SEEDS = range(20)
RES = 0.1


def room(length, width, res=RES, inner=()):
    t = 0.1
    walls = [(0, 0, length, t), (0, width - t, length, width), (0, 0, t, width), (length - t, 0, length, width)]
    return Grid.from_rects((length, width), walls + list(inner), res=res)


WIDE = dict(size=(14.0, 4.0), start=(1.0, 2.0, 0.0), goal=(12.5, 2.0, None))      # 3.8 m clear
NARROW = dict(size=(14.0, 1.4), start=(1.2, 0.7, 0.0), goal=(12.5, 0.7, None))    # 1.2 m clear
# 1.4 m clear: a wall-to-wall ghost still leaves no plan, but the assumed lateral creep
# does not push the robot into the known 1.2 m-corridor blocked_turn limit (runbook 0.0)
CORR = dict(size=(14.0, 1.6), start=(1.2, 0.8, 0.0), goal=(12.5, 0.8, None))
ARRIVE_TRUE_M = 0.35    # true pose: 0.25 m on the measured pose + coast + 2 cm localization noise


class Run(object):
    """One simulated goal with the invariant checks of the module docstring."""

    def __init__(self, test, grid, scene, seed, world=None, person_s=0.0, person_trigger_m=2.2,
                 raytrace_range=3.5, ghosts=(), goal=None):
        self.test = test
        self.clock = VirtualClock()
        self.dynamic = []                  # shapes a scenario adds while running
        self.static_world = list(world or [])
        self.sim = SimBridge(grid, start=scene["start"], person_s=person_s, clock=self.clock, seed=seed,
                             world=lambda sim, now: self.static_world + self.dynamic,
                             person_trigger_m=person_trigger_m, costmap=True, raytrace_range=raytrace_range)
        for g in ghosts:
            self.sim.layer.mark_box(*g)
        self.min_gap = float("inf")
        self.events = []
        self.goal(goal or scene["goal"])

    def goal(self, goal):
        self.test.assertIsNone(self.sim.set_goal(*goal))
        self.goal_xy = goal[:2]

    def drive(self, limit_s, on_tick=None, stop=None):
        def tick(sim, rec):
            t = self.test
            t.assertFalse(rec["vx"] and rec["wz"], rec)
            t.assertTrue(rec["health"], (rec["t"], rec["why"]))          # no path_stale / loc_suspect
            t.assertFalse(rec["loc_suspect"])
            t.assertNotEqual(rec["nav"]["route_error"], "no_route")
            x, y, _ = rec["true_pose"]
            for s in sim.shapes:
                self.min_gap = min(self.min_gap, s.dist(x, y))
            if rec["vx"] > 0:
                t.assertTrue(rec["fwd_clear"], rec)
                inside = [p for p in sim.points if 0.0 < p[0] <= 0.6 and abs(p[1]) <= 0.35
                          and math.hypot(*p) >= 0.3]
                t.assertEqual(inside, [], (rec["t"], "forward with a point in the 0.6 m stop box"))
            if on_tick is not None:
                on_tick(sim, rec)
        trace = run_virtual(self.sim, self.clock, limit_s, on_tick=tick, stop=stop)
        self.test.assertGreater(self.min_gap, 0.35, "came too close to an obstacle")
        return trace

    def true_error(self):
        return math.hypot(self.sim.x - self.goal_xy[0], self.sim.y - self.goal_xy[1])


def first_time(trace, pred):
    for r in trace:
        if pred(r):
            return r["t"]
    return None


def offers_after(sim, kind):
    return [t for t, o in sim.offers if o == kind]


# ---------------------------------------------------------------------- (a)
class PassableBoxTests(unittest.TestCase):
    """(a) a 0.4 m box on the route of a 3.8 m wide corridor, x and y jittered per seed."""

    @classmethod
    def setUpClass(cls):
        cls.grid = room(*WIDE["size"])

    @staticmethod
    def box(seed):
        dx, dy = ((seed * 37) % 7 - 3) * 0.1, ((seed * 11) % 5 - 2) * 0.05
        return Box(6.3 + dx, 1.8 + dy, 6.7 + dx, 2.2 + dy)

    def test_waits_detours_within_1m_rejoins_and_arrives(self):
        worst_err, worst_dev = 0.0, 0.0
        for seed in SEEDS:
            with self.subTest(seed=seed):
                run = Run(self, self.grid, WIDE, seed, world=[self.box(seed)])
                devs = []
                trace = run.drive(150.0, on_tick=lambda sim, rec: devs.append(
                    path_deviation(sim.nav.path, sim.nav.nominal, sim.nav.p.dev_skip_m)
                    if sim.nav.path and sim.nav.nominal else 0.0))
                sim = run.sim
                self.assertEqual(trace[-1]["why"], "arrived")
                self.assertLessEqual(run.true_error(), 0.25)
                detour_at, rejoined = offers_after(sim, "detour"), offers_after(sim, "rejoined")
                self.assertEqual(len(detour_at), 1, sim.offers)
                self.assertTrue(rejoined and rejoined[0] > detour_at[0], sim.offers)
                blocked_at = first_time(trace, lambda r: r["why"] == "blocked_forward")
                self.assertIsNotNone(blocked_at)
                # the detour is taken only after detour_wait_s of blocking
                self.assertGreaterEqual(detour_at[0] - blocked_at, sim.nav.p.detour_wait_s - 1e-6)
                self.assertLessEqual(max(devs), sim.nav.p.detour_max_dev_m + 1e-9)
                worst_err, worst_dev = max(worst_err, run.true_error()), max(worst_dev, max(devs))
        print("\n  (a) box: 20/20 detour+rejoined+arrived, worst final error %.2f m, worst path dev %.2f m"
              % (worst_err, worst_dev))

    def test_forward_zones_still_stop_the_robot_during_a_detour(self):
        """A person steps onto the detour path 1.25 m ahead while the robot walks it.

        In front (within the forward zone's half width): zero within 0.5 s. Where the path
        curves away from the walking direction the person can be beside the robot instead
        (about 1 seed in 100): then it need not stop, but must keep 0.6 m away.
        """
        in_front = 0
        for seed in SEEDS:
            with self.subTest(seed=seed):
                run = Run(self, self.grid, WIDE, seed, world=[self.box(seed)])
                state = {"spawned": None, "stopped": None}

                def on_tick(sim, rec):
                    nav = sim.nav
                    if state["spawned"] is None and nav.detour_active and rec["why"] == "straight":
                        x, y = point_ahead(nav.path, rec["pose"], 1.25)
                        run.dynamic.append(Disc(x, y))
                        state["spawned"] = rec["t"]
                        px, py, a = rec["pose"]
                        state["side"] = abs(math.cos(a) * (y - py) - math.sin(a) * (x - px))
                        state["gap"] = float("inf")
                    elif state["spawned"] is not None:
                        if state["stopped"] is None and rec["why"].startswith("blocked_forward"):
                            state["stopped"] = (rec["t"], rec["fwd_block"], nav.detour_active)
                        if run.dynamic:
                            state["gap"] = min(state["gap"], run.dynamic[0].dist(sim.x, sim.y))
                        if run.dynamic and rec["t"] - state["spawned"] >= 2.0:
                            run.dynamic.clear()
                trace = run.drive(180.0, on_tick=on_tick)
                self.assertIsNotNone(state["spawned"], "never walked a detour")
                self.assertGreaterEqual(state["gap"], 0.6)
                if state["side"] > run.sim.clearance.half_width_m and state["stopped"] is None:
                    self.assertEqual(trace[-1]["why"], "arrived")
                    continue
                in_front += 1
                self.assertIsNotNone(state["stopped"], "did not stop for the person on the detour")
                t_stop, block, detouring = state["stopped"]
                self.assertTrue(detouring)
                self.assertIn(block, ("path", "stop"))
                self.assertLess(t_stop - state["spawned"], 0.5)     # next scan + one tick
                self.assertEqual(trace[-1]["why"], "arrived")
                self.assertLessEqual(run.true_error(), ARRIVE_TRUE_M)
        self.assertGreaterEqual(in_front, 18)


def point_ahead(path, pose, ahead_m):
    best = min(range(len(path)), key=lambda i: math.hypot(path[i][0] - pose[0], path[i][1] - pose[1]))
    run = 0.0
    for a, b in zip(path[best:], path[best + 1:]):
        run += math.hypot(b[0] - a[0], b[1] - a[1])
        if run >= ahead_m:
            return b
    return path[-1]


# ---------------------------------------------------------------------- (b)
class BlockedTests(unittest.TestCase):
    """(b) nothing within 1 m: hold zero for good, blocked_long at 60 s; 150 s like V4 case 3."""

    HOLD_S = 150.0

    def hold(self, grid, scene, world, label):
        turned_runs, worst_yaw, late = 0, 0.0, 0.0
        passed = 0
        for seed in SEEDS:
            with self.subTest(seed=seed):
                run = Run(self, grid, scene, seed, world=world)
                st = {"block": None}

                def on_tick(sim, rec):
                    # the stop in front of the obstacle (not a brief side-wall stop on the way)
                    x, y, _ = rec["true_pose"]
                    if (st["block"] is None and rec["why"].startswith(("blocked_forward", "blocked_turn"))
                            and min(w.dist(x, y) for w in world) < 2.0):
                        st["block"] = rec["t"]
                trace = run.drive(self.HOLD_S + 60.0, on_tick=on_tick,
                                  stop=lambda r: st["block"] is not None and r["t"] - st["block"] >= self.HOLD_S)
                t_block = st["block"]
                self.assertIsNotNone(t_block)
                after = [r for r in trace if r["t"] >= t_block]
                self.assertGreaterEqual(after[-1]["t"] - t_block, self.HOLD_S - 0.1)
                # zero speed for good: never forward again; at most a small in-place re-align
                # (PathFollower SETTLE checks the heading before the forward zone - existing behaviour)
                self.assertEqual([(r["t"], r["why"]) for r in after if r["vx"]], [])
                x0, y0, a0 = after[0]["true_pose"]
                self.assertLess(max(math.hypot(r["true_pose"][0] - x0, r["true_pose"][1] - y0)
                                    for r in after), 0.3)                    # coast only
                yaw = max(abs(math.degrees(math.atan2(math.sin(r["true_pose"][2] - a0),
                                                      math.cos(r["true_pose"][2] - a0)))) for r in after)
                self.assertLess(yaw, 30.0)
                moving = [r["t"] for r in after if r["wz"]]
                last_motion = moving[-1] if moving else t_block
                # blocked_long exactly blocked_alarm_s after the last (in-place) motion, then for good
                quiet = [r for r in after if r["t"] > last_motion]
                t_long = first_time(quiet, lambda r: r["why"].startswith("blocked_long:"))
                if after[-1]["t"] - last_motion >= run.sim.nav.p.blocked_alarm_s + 1.5:
                    self.assertIsNotNone(t_long)
                    at_long = next(r for r in quiet if r["t"] == t_long)
                    self.assertAlmostEqual(at_long["nav"]["blocked_s"], run.sim.nav.p.blocked_alarm_s, delta=0.06)
                    self.assertTrue(all(r["why"].startswith("blocked_long:") for r in quiet if r["t"] >= t_long))
                self.assertEqual(run.sim.nav.detours, 0)
                if moving:
                    turned_runs += 1
                    late = max(late, last_motion - t_block)
                worst_yaw = max(worst_yaw, yaw)
                passed += 1
        print("\n  (b) %s: %d/20 held zero %.0f s (no forward); %d runs re-aligned in place "
              "(last %.1f s after the stop, worst %.0f deg); blocked_long 60 s after the last motion"
              % (label, passed, self.HOLD_S, turned_runs, late, worst_yaw))

    def test_corridor_blocked_wall_to_wall(self):
        # 1.4 m corridor, box across it: the live planner has no path at all. (In 1.2 m the
        # assumed lateral creep sometimes ends in the known blocked_turn hold before the box -
        # also zero speed, but not this rule; see runbook 0.0 / 0.00.)
        grid = room(*CORR["size"])
        self.hold(grid, CORR, [Box(6.5, 0.1, 6.9, 1.5)], "1.4 m corridor blocked")

    def test_only_way_round_leaves_the_route_by_more_than_1m(self):
        # 3.8 m corridor, barrier from the right wall leaves a 1.0 m gap at y 2.9..3.9:
        # the live plan passes at y ~3.4, i.e. ~1.4 m off the nominal y = 2.0
        grid = room(*WIDE["size"])
        self.hold(grid, WIDE, [Box(6.5, 0.1, 6.9, 2.9)], "way round 1.4 m off the route")


# ---------------------------------------------------------------------- (c)
class BriefPersonTests(unittest.TestCase):
    """(c) a person steps onto the robot's path 1.75 m ahead while it walks, leaves after 1.0-2.8 s."""

    def test_stops_only_and_resumes(self):
        grid = room(*WIDE["size"])
        resumes, passed = [], 0
        for seed in SEEDS:
            with self.subTest(seed=seed):
                person_s = 1.0 + 1.8 * ((seed * 7) % 20) / 19.0
                run = Run(self, grid, WIDE, seed)
                seen = {"on": None, "off": None, "spot": None}

                def on_tick(sim, rec):
                    if seen["on"] is None and rec["why"] == "straight" and 4.5 <= rec["true_pose"][0] <= 8.0:
                        x, y = point_ahead(sim.nav.path, rec["pose"], 1.75)
                        run.dynamic.append(Disc(x, y))
                        seen["on"], seen["spot"] = rec["t"], (x, y)
                    elif seen["on"] is not None and seen["off"] is None and rec["t"] - seen["on"] >= person_s:
                        run.dynamic.clear()
                        seen["off"] = rec["t"]
                trace = run.drive(120.0, on_tick=on_tick)
                sim = run.sim
                self.assertIsNotNone(seen["off"])
                self.assertEqual(trace[-1]["why"], "arrived")
                self.assertLessEqual(run.true_error(), ARRIVE_TRUE_M)
                self.assertEqual(sim.nav.detours, 0, sim.offers)
                self.assertNotIn("detour", [o for _t, o in sim.offers])
                blocked = [r for r in trace if r["why"].startswith("blocked")]
                self.assertTrue(blocked, "never stopped for the person")
                self.assertLess(len(blocked) / SimBridge.RATE_HZ, sim.nav.p.detour_wait_s)
                # the person's cells leave the costmap once the lidar sees through them
                sx, sy = seen["spot"]
                self.assertEqual(run.sim.layer.count_in(sx - 0.6, sy - 0.6, sx + 0.6, sy + 0.6), 0)
                t_go = first_time([r for r in trace if r["t"] > seen["off"]], lambda r: r["vx"] or r["wz"])
                resumes.append(t_go - seen["off"])
                passed += 1
        print("\n  (c) brief person: %d/20 stop-only, resume %.1f-%.1f s after the person left"
              % (passed, min(resumes or [0]), max(resumes or [0])))


# ---------------------------------------------------------------------- (d)
class GhostTests(unittest.TestCase):
    """(d) cells left in the live costmap by a person who has gone."""

    def test_ghost_beside_the_route_is_not_detoured_around(self):
        # partial ghost on the route 6 m ahead: the live plan would swing round it
        grid = room(*WIDE["size"])
        for seed in SEEDS:
            with self.subTest(seed=seed):
                run = Run(self, grid, WIDE, seed, ghosts=[(6.9, 1.6, 7.3, 2.5)])
                devs = []
                trace = run.drive(120.0, on_tick=lambda sim, rec: devs.append(
                    path_deviation(sim.nav.path, sim.nav.nominal, sim.nav.p.dev_skip_m)
                    if sim.nav.path and sim.nav.nominal else 0.0))
                self.assertEqual(trace[-1]["why"], "arrived")
                self.assertEqual(run.sim.nav.detours, 0)
                self.assertLessEqual(max(devs), run.sim.nav.p.nominal_dev_m)   # never a long way round
                self.assertEqual(run.sim.layer.count_in(6.9, 1.6, 7.3, 2.5), 0)

    def test_ghost_across_the_corridor_does_not_stall(self):
        # wall-to-wall ghost 6 m ahead in a 1.4 m corridor: the live plan is empty
        # until the lidar gets within raytrace_range and sees through it
        grid = room(*CORR["size"])
        for seed in SEEDS:
            with self.subTest(seed=seed):
                run = Run(self, grid, CORR, seed, ghosts=[(7.0, 0.1, 7.3, 1.5)])
                trace = run.drive(120.0)
                self.assertEqual(trace[-1]["why"], "arrived")
                self.assertEqual(run.sim.nav.detours, 0)
                self.assertIn("empty", [o for _t, o in run.sim.offers])

    def person_behind(self, raytrace_range, seed):
        """Leg 1 east along a 1.6 m corridor into a room; a person follows 2.6 m behind, stops, and leaves
        when the robot is 4.6 m away (beyond 3.5 m). Leg 2 comes back the same way."""
        grid = room(14.0, 3.4, inner=[(0, 0.1, 9.0, 0.9), (0, 2.5, 9.0, 3.3)])   # 1.6 m corridor x < 9, room beyond
        scene = dict(start=(1.2, 1.7, 0.0))
        run = Run(self, grid, scene, seed, raytrace_range=raytrace_range, goal=(11.5, 1.7, None))
        st = {"phase": 0}

        def on_tick(sim, rec):
            x = rec["true_pose"][0]
            if st["phase"] == 0 and x >= 5.0:
                run.dynamic.append(Disc(x - 2.6, 1.7))
                st["phase"], st["px"] = 1, x - 2.6
            elif st["phase"] == 1 and x - st["px"] >= 4.6:
                run.dynamic.clear()
                st["phase"] = 2
        trace1 = run.drive(90.0, on_tick=on_tick)
        self.assertEqual(trace1[-1]["why"], "arrived")
        px = st["px"]
        ghost = run.sim.layer.count_in(px - 0.6, 0.9, px + 0.6, 2.5)
        run.goal((1.2, 1.7, None))
        trace2 = run.drive(90.0)
        return ghost, trace2, run

    def test_ghost_left_behind_on_the_way_back(self):
        """raytrace_range 3.5 (current): the person's cells stay in the costmap after they left
        (they were > 3.5 m away), the way back still arrives; raytrace_range 6.0 (suggested): the
        cells are cleared as the person leaves. A ghost that blocks the whole corridor is
        test_ghost_across_the_corridor_does_not_stall."""
        for seed in SEEDS:
            with self.subTest(seed=seed, raytrace=3.5):
                ghost, trace2, run = self.person_behind(3.5, seed)
                self.assertGreater(ghost, 0)
                self.assertEqual(trace2[-1]["why"], "arrived")
                self.assertLessEqual(run.true_error(), ARRIVE_TRUE_M)
            with self.subTest(seed=seed, raytrace=6.0):
                ghost, trace2, run = self.person_behind(6.0, seed)
                self.assertEqual(ghost, 0)
                self.assertEqual(trace2[-1]["why"], "arrived")
                self.assertNotIn("empty", [o for _t, o in run.sim.offers])

    def test_route_never_uses_the_live_costmap(self):
        # ghosts cannot make no_route: routing (route_request) plans on the static map only
        grid = room(*CORR["size"])
        run = Run(self, grid, CORR, 0, ghosts=[(7.0, 0.1, 7.3, 1.5), (2.0, 0.1, 2.3, 1.5)])
        run.drive(3.0, stop=lambda r: False)
        self.assertIsNotNone(run.sim.nav.legs)
        self.assertIsNone(run.sim.nav.route_error)


if __name__ == "__main__":
    unittest.main()
