import math
import unittest

from simulation.airport.plan import INITIAL, STANDS, apron, clearance, move, plan, sweep
from simulation.airport.safety import Crossing, Guard, detect, scan


class Airport(unittest.TestCase):
    def test_wing_and_tail(self):
        for x, y, part in [(-21, 17, "wings"), (-36, 6, "tail"), (3, 1, "tug")]:
            gap, actual, _ = clearance(INITIAL, [("cart", x, y, .5, .5)])
            self.assertLess(gap, 0)
            self.assertEqual(actual, part)

    def test_crossing_between_clear_endpoints(self):
        obs = [("post", 8, 0, .1, .1)]
        end = move(INITIAL, 60, 0)
        self.assertGreater(min(clearance(p, obs)[0] for p in (INITIAL, end)), 0)
        self.assertLessEqual(sweep(INITIAL, end, obs)[0], 0)
        self.assertLessEqual(sweep(INITIAL, INITIAL, [], ((0, -5), (0, 5)))[0], 0)

    def test_feasible_and_blocked(self):
        for stand in STANDS:
            route, rejected = plan(stand, apron(stand))
            self.assertIsNotNone(route)
            self.assertIn("wings", [entry[1] for entry in rejected])
            self.assertIsNone(plan(stand, apron(stand, True))[0])

    def test_range_clustering_and_occlusion(self):
        worker = (19, 2)
        candidates = detect(scan(INITIAL, [], worker), [])
        self.assertEqual(len(candidates), 1)
        self.assertLess(math.dist(candidates[0], worker), .35)
        wall = [("truck", 10, 1, 3, 5)]
        self.assertFalse(detect(scan(INITIAL, wall, worker), wall))
        crossing = Crossing()
        self.assertTrue(crossing.update(candidates, 0, 0))
        self.assertTrue(crossing.update([], 0, 0))
        self.assertFalse(crossing.update([(19, 23)], 0, 0))

    def test_hysteresis_and_stop_latch(self):
        guard = Guard()
        guard.update(-15, 36)
        self.assertEqual(guard.warnings, {"ANGLE", "LOAD"})
        guard.update(14, 0)
        self.assertEqual(guard.warnings, {"ANGLE"})
        guard.update(0, 72)
        guard.update(0, 0)
        self.assertEqual(guard.trip, "LOAD")
        for angle, force, stale, reason in [
            (-32, 0, False, "ANGLE"), (None, 0, False, "SENSOR"),
            (0, math.nan, False, "SENSOR"), (0, 0, True, "SENSOR")
        ]:
            guard = Guard()
            guard.update(angle, force, stale)
            self.assertEqual(guard.trip, reason)
