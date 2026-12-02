"""The goal-page simulator (tools/nav_sim.py) on the demo map, virtual clock.

It runs the real Navigator/PathFollower/Clearance; the planner, lidar and
Hiking are stand-ins (see nav_sim.py), so these are behaviour checks of the
bridge logic in a room with racks, not robot predictions.
"""
import math
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE / "tools")]

from mock_rosbridge import write_demo_map  # noqa: E402
from nav_sim import Grid, SimBridge  # noqa: E402

START = (0.0, -0.4, 0.0)


def drive(grid, goal, person_s=0.0, limit_s=180.0):
    clk = [0.0]
    sim = SimBridge(grid, start=START, person_s=person_s, clock=lambda: clk[0])
    assert sim.set_goal(*goal) is None
    whys, min_clear, last_plan, person_seen = [], float("inf"), -1.0, False
    for k in range(int(limit_s * 20)):
        clk[0] = k / 20.0
        if clk[0] - last_plan >= 1.0:
            sim.planner_cycle()
            last_plan = clk[0]
        sim.tick()
        r = sim.record
        whys.append(r["why"])
        person_seen |= r["sim_person"] is not None
        min_clear = min(min_clear, grid.dist[grid.cell(sim.x, sim.y)])
        if r["why"] == "arrived":
            break
    return sim, whys, min_clear, person_seen


class NavSimTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.mkdtemp()
        write_demo_map(cls.dir)
        cls.grid = Grid(str(Path(cls.dir) / "map.yaml"))

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.dir)

    def test_planner_keeps_off_racks_and_refuses_goals_inside(self):
        path = self.grid.plan(START[:2], (8.0, 1.8))
        self.assertTrue(path)
        self.assertGreaterEqual(min(self.grid.dist[self.grid.cell(x, y)] for x, y in path[1:-1]), 0.25)
        self.assertIsNone(self.grid.plan(START[:2], (3.0, 0.9)))         # inside a rack row

    def test_goes_round_the_racks_waits_for_the_person_then_detours(self):
        sim, whys, min_clear, person = drive(self.grid, (8.0, 1.8, math.pi / 2), person_s=8.0)
        self.assertEqual(whys[-1], "arrived")
        self.assertTrue(person)
        self.assertIn("blocked_forward", whys)
        self.assertGreaterEqual(sim.nav.detours, 1)
        self.assertGreater(min_clear, 0.4)
        self.assertLess(abs(math.degrees(sim.yaw) - 90.0), 12.0)

    def test_person_in_a_narrow_aisle_is_waited_out(self):
        # 1.2 m aisle between the rack rows: no detour within 1 m fits, so zero until the person leaves
        sim, whys, min_clear, person = drive(self.grid, (3.5, 1.8, None), person_s=20.0)
        self.assertEqual(whys[-1], "arrived")
        self.assertTrue(person)
        self.assertGreaterEqual(whys.count("blocked_forward") / 20.0, 12.0)   # most of the 20 s
        self.assertEqual(sim.nav.detours, 0)

    def test_default_start_is_inside_the_mapped_room(self):
        # The published map has a wide unknown margin around the room.
        grid = Grid(str(Path(__file__).resolve().parents[2] / "maps" / "room_301" / "map.yaml"))
        sim = SimBridge(grid)
        i = grid.cell(sim.x, sim.y)
        self.assertFalse(grid.unknown[i] or grid.occ[i])
        self.assertTrue(grid.plan((sim.x, sim.y), (0.0, 0.0)))

    def test_goal_closer_than_the_stop_zone_to_a_rack_is_not_reached(self):
        # KNOWN LIMIT: 0.29 m from the end of a rack row, approached head-on, the
        # 0.6 m stop zone sees the rack and holds zero for good (blocked_long).
        sim, whys, _c, _p = drive(self.grid, (6.29, 0.78, None), limit_s=90.0)
        self.assertNotEqual(whys[-1], "arrived")
        self.assertTrue(whys[-1].startswith("blocked_long:"), whys[-1])


if __name__ == "__main__":
    unittest.main()
