import math
import unittest

from simulation.airport.algorithms.planning import move, sweep
from simulation.airport.algorithms.pushback import (
    CASES, Controller, brake_risk, initial, obstacles, reference,
)
from simulation.airport.application.pushback import forward_blocked, in_field, tail_points
from simulation.airport.application.verify import verify_pushback


class Pushback(unittest.TestCase):
    def test_reference_geometry_and_direction(self):
        for case in CASES:
            previous = None
            for direction, path in reference(case):
                if previous:
                    self.assertEqual(previous, path[0][0])
                for (s, steering), (next_state, _) in zip(path, path[1:]):
                    self.assertEqual(move(s, direction*.2, steering), next_state)
                    self.assertLess(abs(steering), .32)
                    self.assertLess(abs(math.degrees(s[2]-s[8])), 32)
                previous = path[-1][0]
        for case, expected in (("p02", 90), ("p03", -90), ("p04", 0)):
            self.assertAlmostEqual(math.degrees(reference(case)[0][1][-1][0][8]), expected)
        self.assertEqual([d for d, _ in reference("p09")], [-1, 1, -1])
        self.assertEqual([d for d, _ in reference("p10")], [-1, 1])

    def test_pushback_feedback_recovers_initial_error(self):
        state = initial("p05")
        path = reference("p05")[0][1]
        controller = Controller()
        steering = 0
        for i in range(len(path)-1):
            previous = steering
            steering, _ = controller.solve(state, path, i, -1, steering)
            self.assertLessEqual(abs(steering-previous), .022001)
            state = move(state, -.2, steering)
        self.assertLess(abs(math.degrees(state[8])), 1.5)
        self.assertLess(math.dist(state[:2], path[-1][0][:2]), .4)

    def test_braking_projects_behind_tail(self):
        state = initial("p01")
        obstacle = [("bus", 113, 0, 1, 1)]
        self.assertEqual(brake_risk(state, -1, 1.5, 0, obstacle, 32), "CLEARANCE")
        self.assertIsNone(brake_risk(state, 1, 1.5, 0, obstacle, 32))
        self.assertEqual(brake_risk(state, -1, 1.6, .25, [], 10), "FOLD")
        path = reference("p06")[0][1]
        gaps = [sweep(a[0], b[0], obstacles("p06"))[0] for a, b in zip(path, path[1:])]
        self.assertGreater(min(gaps), 1.5)

    def test_scanner_filters_nacelles_but_keeps_neighbours(self):
        state = initial("p06")
        for y in [-6.4, 6.4, -7.1, 7.1]:
            scan = (0, math.atan2(y, -23), .01, [math.hypot(y, 23)])
            points = tail_points(scan, state)
            self.assertEqual(bool(points), abs(y) > 6.8)
            if points:
                self.assertTrue(in_field(points[0], state))
        points = tail_points((0, 0, .01, [8, float("inf")]), state)
        self.assertTrue(in_field(points[0], state))
        self.assertTrue(forward_blocked((0, 0, .01, [4])))
        self.assertFalse(forward_blocked((0, 1, .01, [4])))

    def test_interlock_and_signed_evidence(self):
        f = dict(leg=0, direction=-1, command=0, target=0, pose=initial("p09"),
                 encoder=0, v=0, hold=False, trip=None, remaining=0)
        forward = dict(f, leg=1, direction=1)
        run = dict(case="p09", frames=[f]*4+[forward], passed=False)
        verify_pushback(run)
        with self.assertRaisesRegex(ValueError, "gear change"):
            verify_pushback(dict(run, frames=[f]*3+[dict(f, encoder=-1), forward]))
        with self.assertRaisesRegex(ValueError, "signed speed"):
            verify_pushback(dict(run, frames=[f, dict(f, v=-1)]))

    def test_tail_clear_is_not_wing_clear(self):
        from simulation.airport.algorithms.tracking import Track
        from simulation.airport.application.pushback import update_crossing

        state = initial("p07")
        pending = set()
        target = Track(3, 110, 0)
        update_crossing(pending, [target], state)
        self.assertEqual(pending, {3})
        target.y = 12
        update_crossing(pending, [target], state)
        self.assertEqual(pending, {3})
        target.y, target.misses = 21, 1
        update_crossing(pending, [target], state)
        update_crossing(pending, [], state)
        self.assertEqual(pending, {3})
        target.misses = 0
        update_crossing(pending, [target], state)
        self.assertFalse(pending)
