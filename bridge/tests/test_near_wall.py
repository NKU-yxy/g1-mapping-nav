"""Goals close to a wall on the published map (maps/room_301), with the real Clearance.

Static map only: the walls of the pgm are the only thing the "lidar" sees, the robot is a
point that looks along the path. It answers one question: does the bridge itself refuse a
goal the planner reaches? Planner stand-in: tools/nav_sim.Grid.plan.
"""
import math
from pathlib import Path
import random
import sys
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE / "tools")]

from hiking_nav_core import Clearance, FollowerParams, path_in_robot  # noqa: E402
from nav_sim import Grid  # noqa: E402

CENTRE = (2.0, -0.3)


def wall_goals(grid, lo, hi, count):
    cells = [i for i in range(len(grid.dist))
             if lo <= grid.dist[i] < hi and not grid.unknown[i]]
    random.Random(3).shuffle(cells)
    out = []
    for i in cells:
        goal = grid.centre(i)
        path = grid.plan(CENTRE, goal)
        if path:
            out.append((goal, path))
        if len(out) == count:
            break
    return out


def reaches(grid, clearance, goal, path):
    """Walk the path up to where the run-in command is cut; False if the bridge would stop."""
    cut = FollowerParams().coast_m
    for k in range(0, len(path), 3):
        here = path[k]
        if math.hypot(here[0] - goal[0], here[1] - goal[1]) <= cut:
            return True
        j = k
        while j < len(path) - 1 and math.hypot(path[j][0] - here[0], path[j][1] - here[1]) < 0.6:
            j += 1
        pose = (here[0], here[1], math.atan2(path[j][1] - here[1], path[j][0] - here[0]))
        ahead = path_in_robot(pose, path, clearance.forward_far_m + 0.5)
        if not clearance.evaluate(grid.scan(pose, beams=720), path_ahead=ahead)[0]:
            return False
    return True


class NearWallTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = Grid(str(HERE.parent / "maps" / "room_301" / "map.yaml"))

    def rate(self, lo, hi, clearance, count=40):
        goals = wall_goals(self.grid, lo, hi, count)
        self.assertGreaterEqual(len(goals), 20)
        return sum(reaches(self.grid, clearance, g, p) for g, p in goals) / float(len(goals))

    def test_goals_0_40_to_0_50_m_from_a_wall_are_reached(self):
        new = self.rate(0.40, 0.50, Clearance())
        print("\n  goals 0.40-0.50 m from a wall: %.0f %% reached" % (100 * new))
        self.assertGreaterEqual(new, 0.9)

    def test_the_wall_behind_the_goal_is_not_an_obstacle(self):
        old = Clearance(goal_margin_m=9.0, goal_near_m=0.0)       # before 2026-12-02
        before, after = self.rate(0.30, 0.40, old), self.rate(0.30, 0.40, Clearance())
        print("\n  goals 0.30-0.40 m from a wall: %.0f %% -> %.0f %%" % (100 * before, 100 * after))
        self.assertGreater(after, before)

    def test_something_before_the_goal_still_stops(self):
        c = Clearance()
        path = [(0.1 * k, 0.0) for k in range(13)]                # goal 1.2 m ahead
        ahead = path_in_robot((0.0, 0.0, 0.0), path, 2.0)
        self.assertFalse(c.evaluate([(1.1, 0.1)], path_ahead=ahead)[0])
        self.assertFalse(c.evaluate([(1.3, 0.0)], path_ahead=ahead)[0])    # within the margin
        self.assertTrue(c.evaluate([(1.45, 0.0)], path_ahead=ahead)[0])    # the wall behind it
        self.assertFalse(c.evaluate([(0.55, 0.0)], path_ahead=ahead[:3])[0])   # 0.6 m always stops


if __name__ == "__main__":
    unittest.main()
