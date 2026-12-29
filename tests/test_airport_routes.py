import json
import unittest
from pathlib import Path
from unittest.mock import patch
from simulation.airport.application.route import simulate
from simulation.airport.algorithms.planning import sweep
from simulation.airport.algorithms.routing import Stand

CASES = json.loads(Path("simulation/airport/routes.json").read_text())


class Routes(unittest.TestCase):
    def test_closure(self):
        request = CASES["detour"]
        run = simulate(**request)
        old, new = run["plans"]
        self.assertEqual(run["result"], "ARRIVED")
        self.assertEqual(old["goal"], new["goal"])
        self.assertEqual(new["goal"], dict(x=200, y=0, yaw=0))
        self.assertEqual(old["states"][30], new["states"][0])
        self.assertTrue(Stand(*request["target"]).matches(run["final"]))
        obstacle = request["events"][0]["add"]

        def gap(states):
            return min(sweep(a, b, [obstacle])[0] for a, b in zip(states, states[1:]))

        self.assertLess(gap(old["states"]), 0)
        self.assertGreater(gap(new["states"]), 1.49)
        self.assertGreater(gap([r[2] for r in run["trace"][30:]]), 1.49)

    def test_no_route(self):
        request = dict(CASES["blocked"])
        request.pop("expected")
        run = simulate(**request)
        self.assertEqual(run["result"], "BLOCKED")
        self.assertEqual(run["speed"], 0)
        self.assertEqual(run["final"][0], 15)
        self.assertEqual(len(run["plans"][1]["states"]), 1)

    def test_resume(self):
        run = simulate(**CASES["crossing"])
        self.assertEqual(len(run["plans"]), 1)
        self.assertEqual(run["result"], "ARRIVED")
        self.assertEqual([r[3] for r in run["trace"][30:34]], [0]*4)
        self.assertGreater(run["trace"][34][3], 0)

    def test_wrong_endpoint(self):
        with patch("simulation.airport.application.route.search",
                   return_value=[(1., 0., (1., 0., 0.))]):
            for target in ((2., 0., 0.), (1., 0., .05)):
                self.assertEqual(simulate((0., 0., 0.), target)["result"], "MISSED")

    def test_pedestrian_track_loss(self):
        run = simulate(**CASES["pedestrian"])
        self.assertEqual(run["result"], "ARRIVED")
        self.assertEqual(len(run["plans"]), 1)
        for _, reason, state, speed in run["trace"][30:33]:
            self.assertEqual((reason, state[0], speed), ("PEDESTRIAN", 15., 0.))
        self.assertGreater(run["trace"][33][3], 0)
